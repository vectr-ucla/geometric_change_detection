#include "change_manager/change_manager.h"

#include <algorithm>
#include <cstdint>
#include <chrono>
#include <cstring>
#include <limits>
#include <random>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <pcl/point_types.h>

using OptmapSrv = change_detection::srv::OptmapHull;

namespace {
    struct TupleHash {
        std::size_t operator()(const std::tuple<int, int, int>& key) const {
            std::size_t h = std::hash<int>{}(std::get<0>(key));
            h ^= std::hash<int>{}(std::get<1>(key)) + 0x9e3779b9ULL + (h << 6) + (h >> 2);
            h ^= std::hash<int>{}(std::get<2>(key)) + 0x9e3779b9ULL + (h << 6) + (h >> 2);
            return h;
        }
    };

    inline int voxel_index(double coord, double inv_voxel_size) {
        return static_cast<int>(std::floor(coord * inv_voxel_size));
    }

    struct FloatTupleHash {
        std::size_t operator()(const std::tuple<float, float, float>& key) const {
            std::size_t h = std::hash<float>{}(std::get<0>(key));
            h ^= std::hash<float>{}(std::get<1>(key)) + 0x9e3779b9ULL + (h << 6) + (h >> 2);
            h ^= std::hash<float>{}(std::get<2>(key)) + 0x9e3779b9ULL + (h << 6) + (h >> 2);
            return h;
        }
    };

    builtin_interfaces::msg::Time to_time_msg(const rclcpp::Time& time) {
        builtin_interfaces::msg::Time msg;
        int64_t nanoseconds = time.nanoseconds();
        msg.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
        int64_t remainder = nanoseconds % 1000000000LL;
        if (remainder < 0) {
            remainder += 1000000000LL;
            --msg.sec;
        }
        msg.nanosec = static_cast<uint32_t>(remainder);
        return msg;
    }

    bool has_xyz_fields(const sensor_msgs::msg::PointCloud2& cloud) {
        bool has_x = false;
        bool has_y = false;
        bool has_z = false;

        for (const auto& field : cloud.fields) {
            if (field.name == "x") {
                has_x = true;
            } else if (field.name == "y") {
                has_y = true;
            } else if (field.name == "z") {
                has_z = true;
            }
        }

        return has_x && has_y && has_z;
    }
}

ChangeManager::ChangeManager(rclcpp::Node* parent_node)
     : optmap_service_timeout(15),
       optmap_service_radius(1000000.0),
       parent_node(parent_node)
{}

void ChangeManager::set_parent_node(rclcpp::Node* parent_node) {
    this->parent_node = parent_node;
    optmap_client_.reset();
    optmap_client_group_.reset();
}

bool ChangeManager::ensure_optmap_client() {
    if (!parent_node) {
        return false;
    }

    if (!optmap_client_) {
        if (!optmap_client_group_) {
            optmap_client_group_ = parent_node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        }
        optmap_client_ = parent_node->create_client<OptmapSrv>(
            "optmap_service", rmw_qos_profile_services_default, optmap_client_group_);
    }

    if (!optmap_client_->wait_for_service(this->optmap_service_timeout)) {
        RCLCPP_WARN(this->parent_node->get_logger(), "Optmap service not available.");
        return false;
    }

    return true;
}

void ChangeManager::add_changes(
    pcl::PointCloud<PointType>::Ptr points,
    rclcpp::Time time,
    int scene_index,
    bool is_positive
) {
    if (!points || points->empty()) {
        return;
    }

    if (this->cluster_distance <= 0.0) {
        if (static_cast<int>(points->size()) >= this->min_cluster_size) {
            change_list.push_back(Change(points, time, scene_index, is_positive));
            // RCLCPP_INFO(this->parent_node->get_logger(), "Change object added to change manager:\n Time: %f\nis_positive: %d\nscene_index: %d", time.seconds(), is_positive, scene_index);
        }
        return;
    }

    const double inv_voxel = 1.0 / this->cluster_distance;
    const double radius_sq = this->cluster_distance * this->cluster_distance;

    std::vector<std::tuple<int, int, int>> voxel_keys;
    voxel_keys.reserve(points->size());

    std::unordered_map<std::tuple<int, int, int>, std::vector<std::size_t>, TupleHash> voxel_map;
    voxel_map.reserve(points->size());

    for (std::size_t i = 0; i < points->size(); ++i) {
        const Point& p = (*points)[i];
        std::tuple<int, int, int> key = std::make_tuple(
            voxel_index(p.x, inv_voxel),
            voxel_index(p.y, inv_voxel),
            voxel_index(p.z, inv_voxel)
        );
        voxel_keys.push_back(key);
        voxel_map[key].push_back(i);
    }

    std::vector<unsigned char> visited(points->size(), 0);
    std::vector<std::size_t> queue;
    queue.reserve(points->size());

    // BFS to cluster
    for (std::size_t i = 0; i < points->size(); ++i) {
        if (visited[i]) {
            continue;
        }

        std::vector<std::size_t> cluster_indices;
        cluster_indices.reserve(64);

        visited[i] = 1;
        queue.clear();
        queue.push_back(i);

        for (std::size_t qi = 0; qi < queue.size(); ++qi) {
            const std::size_t idx = queue[qi];
            cluster_indices.push_back(idx);

            const std::tuple<int, int, int>& key = voxel_keys[idx];
            const Point& p = (*points)[idx];

            for (int dx = -1; dx <= 1; dx++) {
                for (int dy = -1; dy <= 1; dy++) {
                    for (int dz = -1; dz <= 1; dz++) {
                      std::tuple<int, int, int> neighbor_key = std::make_tuple(
                            std::get<0>(key) + dx,
                            std::get<1>(key) + dy,
                            std::get<2>(key) + dz
                        );
                        auto it = voxel_map.find(neighbor_key);
                        if (it == voxel_map.end()) {
                            continue;
                        }
                        for (std::size_t cand_idx : it->second) {
                            if (visited[cand_idx]) {
                                continue;
                            }
                            const Point& q = (*points)[cand_idx];
                            const double ddx = static_cast<double>(p.x - q.x);
                            const double ddy = static_cast<double>(p.y - q.y);
                            const double ddz = static_cast<double>(p.z - q.z);
                            if ((ddx * ddx + ddy * ddy + ddz * ddz) <= radius_sq) {
                                visited[cand_idx] = 1;
                                queue.push_back(cand_idx);
                            }
                        }
                    }
                }
            }
        }

        // Create object for each cluster and add to Change list
        if (static_cast<int>(cluster_indices.size()) >= this->min_cluster_size) {
            pcl::PointCloud<PointType>::Ptr cluster = std::make_shared<pcl::PointCloud<PointType>>();
            cluster->reserve(cluster_indices.size());
            for (std::size_t idx : cluster_indices) {
                cluster->push_back((*points)[idx]);
            }

            change_list.push_back(Change(cluster, time, scene_index, is_positive));
            // RCLCPP_INFO(this->parent_node->get_logger(), "Change object added to change manager:\n Time: %f\nis_positive: %d\nscene_index: %d", time.seconds(), is_positive, scene_index);
        }
    }
}

sensor_msgs::msg::PointCloud2 ChangeManager::publish_environment_at(builtin_interfaces::msg::Time time, int num_scans) {
    sensor_msgs::msg::PointCloud2 cloud_ros;

    if (!parent_node) {
        return cloud_ros;
    }

    if (num_scans <= 0) {
        RCLCPP_WARN(this->parent_node->get_logger(), "Invalid num_scans value %d.", num_scans);
        return cloud_ros;
    }

    if (!ensure_optmap_client()) {
        return cloud_ros;
    }

    auto request = std::make_shared<OptmapSrv::Request>();

    builtin_interfaces::msg::Time time_zero;
    time_zero.sec = 0;
    time_zero.nanosec = 0;

    rclcpp::Time ros_time(time);

    request->num_scans = num_scans;
    request->x = { 0.0 };
    request->y = { 0.0 };
    request->z = { 0.0 };
    request->r = { this->optmap_service_radius };
    request->t1 = time_zero;
    request->t2 = time;

    auto future = optmap_client_->async_send_request(request);
    if (future.wait_for(this->optmap_service_timeout) != std::future_status::ready) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "Optmap service call timed out.");
        return cloud_ros;
    }

    auto response = future.get();
    if (!response || !response->success) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "Optmap service call failed.");
        return cloud_ros;
    }

    pcl::PointCloud<PointType>::Ptr base_map(std::make_shared<pcl::PointCloud<PointType>>());
    for (const auto& submap_cloud : response->submap) {
        pcl::PointCloud<PointType> cloud;
        pcl::fromROSMsg(submap_cloud, cloud);
        *base_map += cloud;
    }

    if (base_map->empty()) {
        pcl::toROSMsg(*base_map, cloud_ros);
        cloud_ros.header.stamp = ros_time;
        cloud_ros.header.frame_id = this->frame_id;
        return cloud_ros;
    }

    if (change_list.empty()) {
        pcl::toROSMsg(*base_map, cloud_ros);
        cloud_ros.header.stamp = ros_time;
        cloud_ros.header.frame_id = this->frame_id;
        return cloud_ros;
    }

    std::vector<const Change*> applicable_changes;

    for (const Change& change : change_list) {
        if (!change.points || change.points->empty() || change.stamp > ros_time) {
            continue;
        }

        applicable_changes.push_back(&change);
    }

    const double eps = (removal_epsilon > 0.0) ? removal_epsilon : 0.1;
    const double inv_eps = 1.0 / eps;

    std::unordered_set<std::tuple<int, int, int>, TupleHash> removed_points;

    for (const Change* change : applicable_changes) {
        if (change->is_positive) {
            for (const Point& p : *change->points) {
                std::tuple<int, int, int> point_key = std::make_tuple(
                    static_cast<int>(std::llround(p.x * inv_eps)),
                    static_cast<int>(std::llround(p.y * inv_eps)),
                    static_cast<int>(std::llround(p.z * inv_eps))
                );
                if (removed_points.count(point_key) == 1) {
                    removed_points.erase(point_key);
                }
            }
        } else {
            for (const Point& p : *change->points) {
                std::tuple<int, int, int> point_key = std::make_tuple(
                    static_cast<int>(std::llround(p.x * inv_eps)),
                    static_cast<int>(std::llround(p.y * inv_eps)),
                    static_cast<int>(std::llround(p.z * inv_eps))
                );
                removed_points.insert(point_key);
            }
        }
    }

    pcl::PointCloud<PointType> filtered;
    filtered.reserve(base_map->size());
    for (const Point& p : *base_map) {
        std::tuple<int, int, int> point_key = std::make_tuple(
            static_cast<int>(std::llround(p.x * inv_eps)),
            static_cast<int>(std::llround(p.y * inv_eps)),
            static_cast<int>(std::llround(p.z * inv_eps))
        );

        if (removed_points.count(point_key) == 0) {
            filtered.push_back(p);
        } 
    }

    pcl::toROSMsg(filtered, cloud_ros);
    cloud_ros.header.stamp = ros_time;
    cloud_ros.header.frame_id = this->frame_id;
    return cloud_ros;
}

sensor_msgs::msg::PointCloud2 ChangeManager::get_changes() {
    sensor_msgs::msg::PointCloud2 cloud_ros;

    if (change_list.empty()) {
        return cloud_ros;
    }

    std::size_t total_points = 0;
    for (const Change& change : change_list) {
        total_points += change.points->size();
    }

    pcl::PointCloud<pcl::PointXYZRGB> combined;
    combined.reserve(total_points);

    for (const Change& change : change_list) {
        const std::uint8_t r = change.is_positive ? 0 : 255;
        const std::uint8_t g = 0;
        const std::uint8_t b = change.is_positive ? 255 : 0;

        for (const Point& p : *change.points) {
            pcl::PointXYZRGB colored;
            colored.x = p.x;
            colored.y = p.y;
            colored.z = p.z;
            colored.r = r;
            colored.g = g;
            colored.b = b;
            combined.push_back(colored);
        }
    }

    pcl::toROSMsg(combined, cloud_ros);
    cloud_ros.header.stamp = this->parent_node->get_clock()->now();
    cloud_ros.header.frame_id = this->frame_id;
    return(cloud_ros);
}

sensor_msgs::msg::PointCloud2 ChangeManager::get_changes_between_times(rclcpp::Time t1, rclcpp::Time t2) {
    sensor_msgs::msg::PointCloud2 cloud_ros;

    if (change_list.empty()) {
        return cloud_ros;
    }

    if (t2 < t1) {
        std::swap(t1, t2);
    }

    std::size_t total_points = 0;
    for (const Change& change : change_list) {
        if (change.stamp >= t1 && change.stamp <= t2) {
            total_points += change.points->size();
        }
    }

    if (total_points == 0) {
        cloud_ros.header.stamp = t2;
        cloud_ros.header.frame_id = this->frame_id;
        return cloud_ros;
    }

    pcl::PointCloud<pcl::PointXYZRGB> combined;
    combined.reserve(total_points);

    for (const Change& change : change_list) {
        if (change.stamp < t1 || change.stamp > t2) {
            continue;
        }

        const std::uint8_t r = change.is_positive ? 0 : 255;
        const std::uint8_t g = 0;
        const std::uint8_t b = change.is_positive ? 255 : 0;

        for (const Point& p : *change.points) {
            pcl::PointXYZRGB colored;
            colored.x = p.x;
            colored.y = p.y;
            colored.z = p.z;
            colored.r = r;
            colored.g = g;
            colored.b = b;
            combined.push_back(colored);
        }
    }

    pcl::toROSMsg(combined, cloud_ros);
    cloud_ros.header.stamp = t2;
    cloud_ros.header.frame_id = this->frame_id;
    return cloud_ros;
}

bool ChangeManager::get_scene_at(
    rclcpp::Time t1, rclcpp::Time t2, const std::vector<Eigen::Vector2f>& scene_hull, int num_scans, const std::string& label,
    std::vector<pcl::PointCloud<PointType>::Ptr>& output_scans, std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>>& output_poses)
{
    std::vector<Eigen::Vector2f> hull_vertices = scene_hull;
    if (hull_vertices.size() >= 2 && (hull_vertices.front() - hull_vertices.back()).norm() < 0.0001f) {
        hull_vertices.pop_back();
    }

    if (hull_vertices.size() < 3) {
        if (parent_node) {
            RCLCPP_ERROR(this->parent_node->get_logger(), "%s hull contains fewer than 3 vertices.", label.c_str());
        }
        return false;
    }

    if (!query_optmap(hull_vertices, static_cast<float>(size_inflation), t1, t2, num_scans, label, output_scans, output_poses)) {
        return false;
    }

    // The submap can span multiple past traversals of the scene. Points that were
    // detected as negative changes within [t1, t2] have since disappeared, so remove
    // them from the older scans to obtain the scene as it existed at t2.
    apply_negative_changes(output_scans, t1, t2);

    return true;
}

bool ChangeManager::query_optmap(
    const std::vector<Eigen::Vector2f>& vertices, float radius, rclcpp::Time t1, rclcpp::Time t2, int num_scans, const std::string& label,
    std::vector<pcl::PointCloud<PointType>::Ptr>& output_scans, std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>>& output_poses)
{
    output_scans.clear();
    output_poses.clear();

    if (!parent_node) {
        return false;
    }

    if (num_scans <= 0) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "Invalid num_scans value %d for %s.", num_scans, label.c_str());
        return false;
    }

    if (vertices.empty()) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "%s query contains no vertices.", label.c_str());
        return false;
    }

    if (t2 < t1) {
        std::swap(t1, t2);
    }

    if (!ensure_optmap_client()) {
        return false;
    }

    auto request = std::make_shared<OptmapSrv::Request>();
    request->num_scans = num_scans;
    request->x.reserve(vertices.size());
    request->y.reserve(vertices.size());
    request->z.reserve(vertices.size());
    for (const auto& vertex : vertices) {
        request->x.push_back(vertex.x());
        request->y.push_back(vertex.y());
        request->z.push_back(0.0f);
    }
    request->r = {radius};
    request->t1 = to_time_msg(t1);
    request->t2 = to_time_msg(t2);

    auto future = optmap_client_->async_send_request(request);
    if (future.wait_for(this->optmap_service_timeout) != std::future_status::ready) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "OptMap service call for %s timed out.", label.c_str());
        return false;
    }

    auto response = future.get();
    if (!response) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "OptMap service call for %s returned a null response.", label.c_str());
        return false;
    }

    if (!response->success) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "OptMap service call for %s failed.", label.c_str());
        return false;
    }

    if (response->submap.empty()) {
        RCLCPP_ERROR(this->parent_node->get_logger(), "%s response contains no scans.", label.c_str());
        return false;
    }

    if (response->submap.size() != response->poses.poses.size()) {
        RCLCPP_ERROR(
            this->parent_node->get_logger(),
            "%s response contains %zu scans but %zu poses.",
            label.c_str(),
            response->submap.size(),
            response->poses.poses.size());
        return false;
    }

    std::vector<pcl::PointCloud<PointType>::Ptr> submap_scans;
    submap_scans.reserve(response->submap.size());

    for (std::size_t i = 0; i < response->submap.size(); ++i) {
        const std::string entry_label = label + "[" + std::to_string(i) + "]";
        if (!has_xyz_fields(response->submap[i])) {
            RCLCPP_ERROR(this->parent_node->get_logger(), "%s does not contain x, y, and z fields.", entry_label.c_str());
            return false;
        }

        auto cloud = std::make_shared<pcl::PointCloud<PointType>>();
        pcl::fromROSMsg(response->submap[i], *cloud);
        submap_scans.push_back(cloud);
    }

    std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> poses;
    poses.reserve(response->poses.poses.size());
    for (const auto& pose : response->poses.poses) {
        Eigen::Vector3f position(pose.position.x, pose.position.y, pose.position.z);
        Eigen::Quaternionf orientation(
            pose.orientation.w,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z);
        poses.emplace_back(position, orientation);
    }

    output_scans = std::move(submap_scans);
    output_poses = std::move(poses);

    return true;
}

void ChangeManager::apply_negative_changes(
    std::vector<pcl::PointCloud<PointType>::Ptr>& scans, rclcpp::Time t1, rclcpp::Time t2)
{
    if (t2 < t1) {
        std::swap(t1, t2);
    }

    const double eps = (removal_epsilon > 0.0) ? removal_epsilon : 0.1;
    const double inv_eps = 1.0 / eps;

    // Combine every applicable negative change into a single voxel-key set so each
    // scan only has to be filtered once, regardless of how many changes apply.
    std::unordered_set<std::tuple<int, int, int>, TupleHash> removal_keys;
    for (const Change& change : change_list) {
        if (change.is_positive || !change.points || change.stamp < t1 || change.stamp > t2) {
            continue;
        }
        removal_keys.reserve(removal_keys.size() + change.points->size());
        for (const Point& p : *change.points) {
            removal_keys.insert(std::make_tuple(
                static_cast<int>(std::llround(p.x * inv_eps)),
                static_cast<int>(std::llround(p.y * inv_eps)),
                static_cast<int>(std::llround(p.z * inv_eps))
            ));
        }
    }

    if (removal_keys.empty()) {
        return;
    }

    for (auto& scan : scans) {
        if (!scan || scan->empty()) {
            continue;
        }
        pcl::PointCloud<PointType>::Ptr filtered_scan = std::make_shared<pcl::PointCloud<PointType>>();
        filtered_scan->reserve(scan->size());
        for (const Point& p : *scan) {
            std::tuple<int, int, int> key = std::make_tuple(
                static_cast<int>(std::llround(p.x * inv_eps)),
                static_cast<int>(std::llround(p.y * inv_eps)),
                static_cast<int>(std::llround(p.z * inv_eps))
            );
            if (removal_keys.count(key) == 0) {
                filtered_scan->push_back(p);
            }
        }
        scan = filtered_scan;
    }
}
