#include "change_detect/change_detection_node.h"

namespace {
constexpr int kDefaultPublishSceneScans = 200;
constexpr std::size_t kMaxChangeDetectionQueueSize = 10;
}

namespace bg = boost::geometry;

static std::vector<Eigen::Vector2f> convexHull(const std::vector<Eigen::Vector3f>& positions)
{
    using Pt = bg::model::d2::point_xy<float>;
    using Mpt = bg::model::multi_point<Pt>;
    using Poly = bg::model::polygon<Pt>;

    std::vector<Eigen::Vector2f> hull_out;
    if (positions.empty()) return hull_out;

    Mpt mp;
    for (const auto& p : positions) {
        mp.push_back(Pt(p.x(), p.y()));
    }

    // Compute convex hull of points
    Poly hull_poly;
    bg::convex_hull(mp, hull_poly);
    bg::correct(hull_poly); // remove duplicate consecutive points
    const auto& ring = hull_poly.outer();

    // Boost::geometry sometimes returns a closed hull (first and last point repeated), only return open hull
    if (ring.empty()) return hull_out;
    const bool is_closed = (ring.size() >= 2 && bg::equals(ring.front(), ring.back()));
    const std::size_t n = is_closed ? (ring.size() - 1) : ring.size();
    for (std::size_t i = 0; i < n; ++i) {
        hull_out.emplace_back(bg::get<0>(ring[i]), bg::get<1>(ring[i]));
    }

    return hull_out;
}

static float cross2D(const Eigen::Vector2f& a, const Eigen::Vector2f& b)
{
    return a.x() * b.y() - a.y() * b.x();
}

static float dist2(const Eigen::Vector2f& a, const Eigen::Vector2f& b)
{
    return (a - b).squaredNorm();
}

static float polygonArea(const std::vector<Eigen::Vector2f>& hull)
{
    if (hull.size() < 3) return 0.0f;

    using Pt = bg::model::d2::point_xy<float>;
    using Poly = bg::model::polygon<Pt>;

    Poly poly;
    auto& ring = poly.outer();
    ring.reserve(hull.size() + 1);

    for (const auto& p : hull) {
        ring.emplace_back(p.x(), p.y());
    }

    // Close the polygon explicitly
    ring.emplace_back(hull.front().x(), hull.front().y());

    bg::correct(poly);   // ensure proper orientation & closure
    return std::abs(bg::area(poly));
}

static float polygonDiameter(const std::vector<Eigen::Vector2f>& hull)
{
    int n = hull.size();
    if (n < 2) {return 0.0f;}
    if (n == 2) {return std::sqrt(dist2(hull[0], hull[1]));}

    // Rotating calipers for convex polygon diameter.
    // Works for CW or CCW ordering as long as it's consistent.
    int j = 1;
    float best_d2 = 0.0f;

    auto area2 = [&](int i, int k, int m) -> float {
        // Twice signed area of triangle (hull[i], hull[k], hull[m])
        return cross2D(hull[k] - hull[i], hull[m] - hull[i]);
    };

    // Find an initial antipodal point for i=0 by maximizing area with edge (0->1).
    while (std::abs(area2(0, 1, (j + 1) % n)) > std::abs(area2(0, 1, j))) {
        j = (j + 1) % n;
    }

    for (int i = 0; i < n; ++i) {
        const int ni = (i + 1) % n;

        // Update best distances for current i
        best_d2 = std::max(best_d2, dist2(hull[i], hull[j]));
        best_d2 = std::max(best_d2, dist2(hull[ni], hull[j]));

        // Advance j while area increases (antipodal move)
        while (std::abs(area2(i, ni, (j + 1) % n)) > std::abs(area2(i, ni, j))) {
            j = (j + 1) % n;
            best_d2 = std::max(best_d2, dist2(hull[i], hull[j]));
            best_d2 = std::max(best_d2, dist2(hull[ni], hull[j]));
        }
    }

    return std::sqrt(best_d2);
}

ChangeDetectorNode::ChangeDetectorNode()
: rclcpp::Node("change_detector"),
  changeManager(this) {

    float unique_scan_dist = this->declare_parameter("change_detect_params.unique_scan_dist", 0.01);
    this->featureList.update_unique_scan_dist(unique_scan_dist);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    this->base_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("base_cloud", qos);
    this->pos_diff_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("pos_diff_cloud", qos);
    this->neg_diff_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("neg_diff_cloud", qos);
    this->ground_plane_base_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("base_ground_cloud", qos);
    this->ground_plane_new_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("new_ground_cloud", qos);
    this->new_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_cloud", qos);
    this->scene_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("scene_areas", qos);

    this->change_manager_change_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("change_manager/changes", qos);
    this->change_manager_scene_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("change_manager/stamped_scene", qos);
    this->change_manager_changes_between_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("change_manager/changes_between_times", qos);
    auto qos_ = rclcpp::QoS(rclcpp::KeepLast(5));
    this->positive_change_list_pub = this->create_publisher<change_detection::msg::ChangeList>("change_manager/positive_changes_list", qos_);
    this->negative_change_list_pub = this->create_publisher<change_detection::msg::ChangeList>("change_manager/negative_changes_list", qos_);
    this->change_manager_publish_changes_srv = this->create_service<std_srvs::srv::Trigger>(
        "change_manager/publish_changes",
        std::bind(&ChangeDetectorNode::handleChangeManagerPublishChanges, this, std::placeholders::_1, std::placeholders::_2)
    );
    this->change_manager_publish_scene_srv = this->create_service<change_detection::srv::PublishSceneAtTime>(
        "change_manager/publish_scene_at",
        std::bind(&ChangeDetectorNode::handlePublishSceneAtTime, this, std::placeholders::_1, std::placeholders::_2)
    );
    this->change_manager_changes_between_srv = this->create_service<change_detection::srv::PublishChangesBetweenTimes>(
        "change_manager/publish_changes_between_times",
        std::bind(&ChangeDetectorNode::handlePublishChangesBetweenTimes, this, std::placeholders::_1, std::placeholders::_2)
    );
    this->change_manager_save_maps_srv = this->create_service<std_srvs::srv::Trigger>(
        "change_manager/save_maps",
        std::bind(&ChangeDetectorNode::saveMaps, this, std::placeholders::_1, std::placeholders::_2)
    );

    this->poseSub = this->create_subscription<change_detection::msg::OptmapPose>(
        "pose",
        1,
        std::bind(&ChangeDetectorNode::callbackPose, this, std::placeholders::_1));
    
    this->descSub = this->create_subscription<change_detection::msg::Descriptor>(
        "desc",
        1,
        std::bind(&ChangeDetectorNode::callbackDescriptor, this, std::placeholders::_1));

    getParams();

    this->changeManager.frame_id = this->frame_id;
    this->changeManager.size_inflation = this->size_inflation;

    this->publish_timer = this->create_wall_timer(
        this->map_pub_timer, std::bind(&ChangeDetectorNode::publishMaps, this));

    this->making_scene = false;

    change_detection_worker_active = true;
    change_detection_worker_thread = std::thread(&ChangeDetectorNode::processChangeDetectionQueue, this);
}

ChangeDetectorNode::~ChangeDetectorNode() {
    {
        std::lock_guard<std::mutex> lock(change_detection_queue_mutex);
        change_detection_worker_active = false;
        std::queue<ChangeDetectionRequest>().swap(change_detection_queue);
    }

    change_detection_queue_cv.notify_all();
    if (change_detection_worker_thread.joinable()) {
        change_detection_worker_thread.join();
    }
}

void ChangeDetectorNode::startNewSession(const char* source) {
    // A scene must never span sessions: close any scene under construction
    if (making_scene) {
        scenes.push_back(cur_scene);
        making_scene = false;
        this->publishScenes();
        if (this->printDebug) {
            RCLCPP_INFO(this->get_logger(), "Closing scene %d at session boundary.",
                        static_cast<int>(scenes.size() - 1));
        }
    }
    this->current_session++;
    this->in_scenes.clear();
    RCLCPP_INFO(this->get_logger(),
                "Multi-session: session %d started (trigger: %s). %zu scene(s) from earlier sessions are eligible change-detection bases.",
                this->current_session, source, scenes.size());
}

void ChangeDetectorNode::getParams(){
    changeDetector.g.n_segments = this->declare_parameter<int>("ground_params.n_segments", 10);
    changeDetector.g.n_bins = this->declare_parameter<int>("ground_params.n_bins", 8);

    changeDetector.g.r_max = this->declare_parameter<double>("ground_params.r_max", 50.0);
    changeDetector.g.r_max_base = changeDetector.g.r_max;
    changeDetector.g.r_min = this->declare_parameter<double>("ground_params.r_min", 1.0);

    changeDetector.g.lowest_z_val = this->declare_parameter<double>("ground_params.lowest_z_val", -1.0);
    changeDetector.g.thr_elevation = this->declare_parameter<double>("ground_params.thr_elevation", 1.0);

    changeDetector.g.thr_uprightness = this->declare_parameter<double>("ground_params.thr_uprightness", 0.707);
    changeDetector.g.thr_dist = this->declare_parameter<double>("ground_params.thr_dist", 0.1);
    changeDetector.g.thr_seeds = this->declare_parameter<double>("ground_params.thr_seeds", 0.1);

    changeDetector.g.num_seed_points = this->declare_parameter<int>("ground_params.num_seed_points", 10);
    changeDetector.g.num_iter = this->declare_parameter<int>("ground_params.num_iter", 3);
    changeDetector.g.min_points = this->declare_parameter<int>("ground_params.min_points", 5);

    changeDetector.g.plane_sim_thresh = this->declare_parameter<double>("ground_params.plane_sim_thresh", 2.0);
    changeDetector.g.plane_dist_thresh = this->declare_parameter<double>("ground_params.plane_dist_thresh", 2.0);

    changeDetector.sensor_fov_angle = this->declare_parameter<double>("change_detect_params.sensor_fov_angle", 45.0);
    changeDetector.sensor_fov_range = this->declare_parameter<double>("change_detect_params.sensor_fov_range", 200.0);
    changeDetector.range_img_theta_step = this->declare_parameter<double>("change_detect_params.range_img_theta_step", 1.0);
    changeDetector.range_img_phi_step = this->declare_parameter<double>("change_detect_params.range_img_phi_step", 0.1);
    changeDetector.thr_range_img_diff = this->declare_parameter<double>("change_detect_params.thr_range_img_diff", 0.05);

    changeDetector.angle_range_start = this->declare_parameter<double>("change_detect_params.angle_range_start", 0.0);
    changeDetector.angle_range_end = this->declare_parameter<double>("change_detect_params.angle_range_end", 360.0);

    changeDetector.dist_thresh_lower = this->declare_parameter<double>("change_detect_params.non_ground.threshold_min", 0.2);
    changeDetector.dist_thresh_upper = this->declare_parameter<double>("change_detect_params.non_ground.threshold_max", 0.2);
    changeDetector.k_nearest_pts = this->declare_parameter<double>("change_detect_params.non_ground.k_nearest_pts", 20.0);

    changeDetector.filter_k_nearest_pts = this->declare_parameter<double>("change_detect_params.non_ground.filter_k_nearest_pts", 20.0);
    changeDetector.filter_dist_thresh_upper = this->declare_parameter<double>("change_detect_params.non_ground.filter_dist_thresh_upper", 0.5);

    changeDetector.printTiming = this->declare_parameter<bool>("print_timing", true);
    changeDetector.saveFullBaseMap = this->declare_parameter<bool>("save_full_base_map", false);
    changeDetector.saveFullNewMap = this->declare_parameter<bool>("save_full_new_map", false);
    changeDetector.voxel_size = this->declare_parameter<double>("voxel_size", 0.0);

    changeManager.cluster_distance = this->declare_parameter<double>("change_manager.cluster_distance", 1.0);
    changeManager.min_cluster_size = this->declare_parameter<int>("change_manager.min_cluster_size", 50);
    changeManager.removal_epsilon = this->declare_parameter<double>("change_manager.removal_epsilon", 0.1);

    this->frame_id = this->declare_parameter<std::string>("change_detect_params.frame_id", this->frame_id);

    this->multiSessionEnable = this->declare_parameter<bool>("change_detect_params.multi_session.enable", false);
    this->autoTriggerTimeJump = this->declare_parameter<double>("change_detect_params.multi_session.auto_trigger_time_jump", 5.0);

    this->max_scene_area = this->declare_parameter<float>("change_detect_params.max_scene_area", 1.0);
    this->max_scene_diameter = this->declare_parameter<float>("change_detect_params.max_scene_diameter", 10.);
    this->max_scene_desc_diff = this->declare_parameter<float>("change_detect_params.max_scene_desc_diff", 0.2);

    changeDetector.g.r_max = changeDetector.g.r_max_base + 0.5*this->max_scene_diameter;

    this->submap_scaling = this->declare_parameter<double>("change_detect_params.submap_scaling", 1.0);
    this->size_inflation = this->declare_parameter<double>("change_detect_params.size_inflation", 0.5);

    this->save_path = this->declare_parameter<std::string>("save_path", "");
    this->publishChangeList = this->declare_parameter<bool>("publish_change_list", true);
    this->printMapPubScreen = this->declare_parameter<bool>("print_map_pub_screen", true);
    this->printTiming = changeDetector.printTiming;
    this->printDebug = this->declare_parameter<bool>("print_debug", true);
    this->map_pub_timer = std::chrono::duration<double>(this->declare_parameter<double>("map_pub_timer", 5.0));
}

void ChangeDetectorNode::callbackPose(const change_detection::msg::OptmapPose::SharedPtr msg) {

    int scan_index = msg->id;
    rclcpp::Time stamp = msg->header.stamp;

    // Multi-session: detect the session boundary on the RAW POSE stream — it is
    // dense and GPU-independent, unlike completed features, whose stamps can
    // have multi-second holes (descriptor warm-up/drops) that fake a jump.
    // Running max: out-of-order arrivals must not rewind the clock.
    if (this->multiSessionEnable && this->autoTriggerTimeJump > 0 &&
        this->has_last_pose_stamp &&
        (stamp - this->last_pose_stamp).seconds() > this->autoTriggerTimeJump) {
        startNewSession("time jump");
    }
    if (!this->has_last_pose_stamp || stamp > this->last_pose_stamp) {
        this->last_pose_stamp = stamp;
        this->has_last_pose_stamp = true;
    }

    Feature::Position pos {
        Eigen::Vector3f(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z),
    };

    bool complete_feat = featureList.append_feature_data(scan_index, [stamp, pos = std::move(pos)](Feature& feature) {
        feature.set_timestamp(stamp);
        feature.set_position(pos);
    });

    if (complete_feat) {
        processFeature();
    }
}

void ChangeDetectorNode::callbackDescriptor(const change_detection::msg::Descriptor::SharedPtr msg) {

    int scan_index = msg->id;
    Feature::Descriptor desc = Eigen::Map<const Eigen::VectorXf>(msg->data.data(), msg->data.size());

    bool complete_feat = featureList.append_feature_data(scan_index, [desc = std::move(desc)](Feature& feature) {
        feature.set_descriptor(desc);
    });

    if (complete_feat) {
        processFeature();
    }
}

void ChangeDetectorNode::processFeature() {

    int last_feat_ind = featureList.get_num_features() - 1;
    Feature& feature = featureList.at(last_feat_ind);

    Eigen::Vector3f point = feature.get_position();
    Eigen::VectorXf desc = feature.get_descriptor();
    rclcpp::Time stamp = feature.get_timestamp();

    // Tigger change detection after we leave a past scene that we have been in but have since left.
    // Otherwise, add current scan to the past scenes with relevant timestamps
    std::vector<int> past_scene_list = inPastScene(point);
    if (past_scene_list.size() > 0 || in_scenes.size() > 0) {

        // Find any scenes that we were in but are now not in, call change detection
        if (past_scene_list != in_scenes) {
            for (int i=0; i<in_scenes.size(); i++) {
                bool left_scene = true;
                int iter = in_scenes[i];
                for (int j=0; j<past_scene_list.size(); j++) {
                    if (iter == past_scene_list[j]) {
                        left_scene = false;
                        break;
                    }
                }

                if (left_scene) {
                    // Multi-session: only detect across a session boundary (base
                    // scene born in an earlier session than the revisit)
                    bool cross_session = scenes[iter].session_id < this->current_session;
                    if (this->multiSessionEnable && !cross_session) {
                        if (this->printDebug) {
                            RCLCPP_INFO(this->get_logger(), "Skipping change detection on scene %d (same session %d); folding revisit into base window.",
                                        iter, scenes[iter].session_id);
                        }
                        // Same-session revisit: merge its window into the base so a
                        // later session compares against everything seen pre-boundary
                        scenes[iter].past_last_time = scenes[iter].recent_last_time;
                        continue;
                    }

                    if (this->printDebug) {
                        RCLCPP_INFO(this->get_logger(), "Queueing change detection on scene %d. \nCenter {x, y}: {%f, %f}. \nTimestamps {t1, t2, t3, t4}: {%f, %f, %f, %f}",
                                    iter, scenes[iter].center[0], scenes[iter].center[1],
                                    scenes[iter].past_init_time.seconds(), scenes[iter].past_last_time.seconds(),
                                    scenes[iter].recent_init_time.seconds(), scenes[iter].recent_last_time.seconds());
                        std::cout << "----------\n";
                    }

                    enqueueChangeDetection(iter);

                    // Update past / recent times. In multi-session mode the base
                    // window must stay pre-boundary, so it never rolls forward.
                    if (!this->multiSessionEnable) {
                        scenes[iter].past_last_time = scenes[iter].recent_last_time; // TODO: After Aiden's structure uncomment this
                    }
                }
            }
        }

        // Add current pose to the scene list
        for (int i=0; i<past_scene_list.size(); i++) {
            bool entered_scene = true;
            int iter = past_scene_list[i];
            for (int j=0; j<in_scenes.size(); j++) {
                if (iter == in_scenes[j]) {
                    entered_scene = false;
                    break;
                }
            }

            if (entered_scene) {
                scenes[iter].recent_init_time = stamp;
                scenes[iter].recent_last_time = stamp;

                if (this->printDebug) {
                    RCLCPP_INFO(this->get_logger(), "Reentered scene %d. \nCenter {x, y}: {%f, %f}. \nTimestamps {t1, t2}: {%f, %f}",
                                iter, scenes[iter].center[0], scenes[iter].center[1],
                                scenes[iter].past_init_time.seconds(), scenes[iter].past_last_time.seconds());
                    std::cout << "----------\n";
                }
            }
            else {
                scenes[iter].recent_last_time = stamp;
            }

            scenes[iter].scan_poses.push_back(point);
        }
    }
    in_scenes = past_scene_list;

    float traj_dist = (trajectory.size() > 0) ? (point - trajectory.back()).norm() : 0;

    if (!making_scene) {
        // Don't start a new scene while in a previous scene
        trajectory.push_back(point);
        trajectory_stamps.push_back(stamp);
        trajectory_distances.push_back(traj_dist);

        if (in_scenes.size() == 0) {
            // Start a new scene with the first pose or after leaving previous scenes
            Scene new_scene;
            new_scene.session_id = this->current_session;
            new_scene.scan_poses.push_back(point);
            new_scene.scan_descriptors.push_back(desc);
            new_scene.hull_vertices = { Eigen::Vector2f(point.x(), point.y()) };
            new_scene.center = Eigen::Vector2f(point.x(), point.y());
            new_scene.past_init_time = stamp;
            new_scene.past_last_time = stamp;
            cur_scene = new_scene;
            cur_desc_diff = 0;

            making_scene = true;

            if (this->printDebug) {
                RCLCPP_INFO(this->get_logger(), "Starting new scene %d. \nFirst point {x,y}: {%f, %f}. \nFirst timestamp %f", 
                            static_cast<int>(scenes.size()), point[0], point[1], stamp.seconds());
                std::cout << "----------\n";
            }
        }

        return;
    }

    // Try expanding the current scene
    std::vector<Eigen::Vector3f> new_poses = cur_scene.scan_poses;
    new_poses.push_back(point);
    std::vector<Eigen::Vector2f> hull = convexHull(new_poses);
    Eigen::Vector2f center(2);
    center << 0, 0;
    for (int i=0; i<new_poses.size(); i++) {
        center += new_poses[i].segment<2>(0);
    }
    center /= static_cast<float>(new_poses.size());

    for (int i=0; i<cur_scene.scan_descriptors.size(); i++) {
        cur_desc_diff = std::max(cur_desc_diff, (cur_scene.scan_descriptors[i] - desc).norm());
    }

    float are = polygonArea(hull);
    float dia = polygonDiameter(hull);
    // std::cout << "Expanding the previous scene, area: " << are << " diameter: " << dia << " cur_desc_diff: " << cur_desc_diff << std::endl;

    // Check if new scene would break constraints
    if (are > max_scene_area || 
        dia > max_scene_diameter || 
        (cur_desc_diff > max_scene_desc_diff && new_poses.size() > 3)) {

        scenes.push_back(cur_scene);
        this->publishScenes();

        if (this->printDebug) {
            RCLCPP_INFO(this->get_logger(), "Closing scene %d. \nCenter {x, y}: {%f, %f}. \ntimestamps {t1, t2}: {%f, %f}",
                        static_cast<int>(scenes.size()-1), cur_scene.center[0], cur_scene.center[1], 
                        cur_scene.past_init_time.seconds(), cur_scene.past_last_time.seconds());
        }

        if (in_scenes.size() > 0) {
            trajectory.push_back(point);
            trajectory_stamps.push_back(stamp);
            trajectory_distances.push_back(traj_dist);

            making_scene = false;

            return;
        }

        Scene new_scene;
        new_scene.session_id = this->current_session;
        new_scene.scan_poses.push_back(point);
        new_scene.scan_descriptors.push_back(desc);
        new_scene.hull_vertices = { Eigen::Vector2f(point.x(), point.y()) };
        new_scene.center = Eigen::Vector2f(point.x(), point.y());
        new_scene.past_init_time = stamp;
        new_scene.past_last_time = stamp;
        cur_scene = new_scene;
        cur_desc_diff = 0;

        trajectory.push_back(point);
        trajectory_stamps.push_back(stamp);
        trajectory_distances.push_back(traj_dist);

        if (this->printDebug) {
            RCLCPP_INFO(this->get_logger(), "Starting new scene %d. \nFirst point {x, y}: {%f, %f}. \nFirst timestamp: %f",
                        static_cast<int>(this->scenes.size()), point[0], point[1], stamp.seconds());
            std::cout << "----------\n";
        }

        return;
    }

    cur_scene.hull_vertices = hull;
    cur_scene.scan_poses.push_back(point);
    cur_scene.scan_descriptors.push_back(desc);
    cur_scene.center = center;
    cur_scene.past_last_time = stamp;
    cur_scene.area = are;
    cur_scene.diam = dia;

    trajectory.push_back(point);
    trajectory_stamps.push_back(stamp);
    trajectory_distances.push_back(traj_dist);
}

float signedArea(const std::vector<Eigen::Vector2f>& hull)
{
    int n = hull.size();

    float a2 = 0.0f;
    for (int i = 0; i < n; ++i) {
        const Eigen::Vector2f& p = hull[i];
        const Eigen::Vector2f& q = hull[(i + 1) % n];
        a2 += cross2D(p, q);
    }
    return a2;
}

bool pointInInflatedHull(
    const std::vector<Eigen::Vector2f>& hull,
    const Eigen::Vector2f& p,
    float inflation)
{
    float eps = 0.00001;

    // Determine orientation (CCW = inside is left of each edge)
    float a2 = signedArea(hull);
    if (std::abs(a2) <= eps) {
        // Nearly collinear polygon. treat as not a valid area
        return false;
    }
    float orient = (a2 > 0.0f) ? +1.0f : -1.0f;

    // For each edge, compute signed distance to its supporting line.
    // Include points that are within 'inflation' of the hull edge.
    // Compute distance to the edge with cross product
    for (int i = 0; i < hull.size(); i++) {
        Eigen::Vector2f a = hull[i];
        Eigen::Vector2f b = hull[(i + 1) % hull.size()];
        Eigen::Vector2f e = b - a;

        float elen = e.norm();
        if (elen <= eps) {continue; }

        float signed_dist = orient * cross2D(e, p - a) / elen;

        if (signed_dist < -inflation) {
            return false;
        }
    }

    return true;
}

std::vector<int> ChangeDetectorNode::inPastScene(Eigen::Vector3f const pose) {
    Eigen::Vector2f pose2d;
    pose2d << pose.x(), pose.y();
    std::vector<int> in;

    if (scenes.size() == 0) { return in; }

    // Find which scene the pose is in, but do not consider the most recent scene
    for (int i=0; i<scenes.size()-1; i++) {
        if (pointInInflatedHull(scenes[i].hull_vertices, pose2d, size_inflation)) {
            in.push_back(i);
        }
    }
    return in;
}

bool ChangeDetectorNode::enqueueChangeDetection(int scene_index) {
    if (scene_index < 0 || scene_index >= static_cast<int>(scenes.size())) {
        RCLCPP_WARN(this->get_logger(), "Ignoring invalid change detection scene index %d.", scene_index);
        return false;
    }

    const Scene& scene = scenes[scene_index];

    if (scene.hull_vertices.size() < 3) {
        RCLCPP_WARN(this->get_logger(),
                    "Scene %d closed with a degenerate hull (%zu vertices); skipping change detection.",
                    scene_index, scene.hull_vertices.size());
        return false;
    }
    ChangeDetectionRequest request;
    request.scene_index = scene_index;
    request.scene_hull = scene.hull_vertices;
    request.center = scene.center;
    request.past_init_time = scene.past_init_time;
    request.past_last_time = scene.past_last_time;
    request.recent_init_time = scene.recent_init_time;
    request.recent_last_time = scene.recent_last_time;
    request.area = scene.area;
    request.diam = scene.diam;

    std::size_t queue_size = 0;
    {
        std::lock_guard<std::mutex> lock(change_detection_queue_mutex);
        if (change_detection_queue.size() >= kMaxChangeDetectionQueueSize) {
            RCLCPP_WARN(
                this->get_logger(),
                "Change detection queue is full (%zu/%zu); dropping scene %d trigger.",
                change_detection_queue.size(),
                kMaxChangeDetectionQueueSize,
                scene_index);
            return false;
        }

        change_detection_queue.push(std::move(request));
        queue_size = change_detection_queue.size();
    }

    change_detection_queue_cv.notify_one();

    if (this->printDebug) {
        RCLCPP_INFO(this->get_logger(), "Change detection queue size: %zu/%zu.", queue_size, kMaxChangeDetectionQueueSize);
    }

    return true;
}

void ChangeDetectorNode::processChangeDetectionQueue() {
    while (rclcpp::ok()) {
        ChangeDetectionRequest request;
        {
            std::unique_lock<std::mutex> lock(change_detection_queue_mutex);
            change_detection_queue_cv.wait(lock, [this]() {
                return !change_detection_queue.empty() || !change_detection_worker_active;
            });

            if (!change_detection_worker_active) {
                return;
            }

            request = std::move(change_detection_queue.front());
            change_detection_queue.pop();
        }

        auto total_start_time = std::chrono::steady_clock::now();
        change_calls++;

        if (this->printDebug) {
            RCLCPP_INFO(this->get_logger(), "Triggering change detection on scene %d. \nCenter {x, y}: {%f, %f}. \nTimestamps {t1, t2, t3, t4}: {%f, %f, %f, %f}",
                        request.scene_index, request.center[0], request.center[1],
                        request.past_init_time.seconds(), request.past_last_time.seconds(),
                        request.recent_init_time.seconds(), request.recent_last_time.seconds());
            std::cout << "----------\n";
        }

        triggerChangeDetection(request);

        auto total_end_time = std::chrono::steady_clock::now();
        double total_time = std::chrono::duration<double, std::milli>(total_end_time - total_start_time).count();
        if (change_calls == 1) {
            avg_total_change_detection_time = total_time;
        }
        else {
            avg_total_change_detection_time = (avg_total_change_detection_time * (change_calls - 1)) + total_time;
            avg_total_change_detection_time /= change_calls;
        }
        if (this->printTiming) {
            std::cout << "Change Detection Total Time: " << total_time << " ms" << std::endl;
            std::cout << "Average Total Time: " << avg_total_change_detection_time << " ms" << std::endl;
            std::cout << "Number of Change Detections: " << change_calls << std::endl;
        }
    }
}

void ChangeDetectorNode::triggerChangeDetection(const ChangeDetectionRequest& request) {
    // Look at the queried scene for pose constraints + time constraints using past and recent

    std::vector<Eigen::Vector2f> scene_hull = request.scene_hull;
    rclcpp::Time t1a = request.past_init_time;
    rclcpp::Time t1b = request.past_last_time;
    rclcpp::Time t2a = request.recent_init_time;
    rclcpp::Time t2b = request.recent_last_time;

    int num_scans = static_cast<int>(std::floor(
        this->submap_scaling * std::max(request.area / 4.2f, request.diam / 1.5f)));
    num_scans = std::max(num_scans, 1);

    std::string label1 = "scene " + std::to_string(request.scene_index) + " past map";
    std::string label2 = "scene " + std::to_string(request.scene_index) + " recent map";

    auto optmap_start_time = std::chrono::steady_clock::now();

    std::vector<pcl::PointCloud<PointType>::Ptr> submap1_scans;
    std::vector<pcl::PointCloud<PointType>::Ptr> submap2_scans;
    std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> poses1, poses2;

    bool submap1_valid = changeManager.get_scene_at(t1a, t1b, scene_hull, num_scans, label1, submap1_scans, poses1);
    bool submap2_valid = changeManager.get_scene_at(t2a, t2b, scene_hull, num_scans, label2, submap2_scans, poses2);
    
    auto optmap_end_time = std::chrono::steady_clock::now();
    double optmap_time = std::chrono::duration<double, std::milli>(optmap_end_time - optmap_start_time).count();
    if (change_calls == 1) {
        avg_optmap_time = optmap_time;
    }
    else {
        avg_optmap_time = (avg_optmap_time * (change_calls - 1)) + optmap_time;
        avg_optmap_time /= change_calls;
    }
    if (this->printTiming) {
        std::cout << "OptMap Call Time: " << optmap_time << " ms" << std::endl;
        std::cout << "Average OptMap Call Time: " << avg_optmap_time << " ms" << std::endl;
    }

    if (!submap1_valid || !submap2_valid) {
        RCLCPP_ERROR(this->get_logger(), "One or both OptMap scene loads failed.");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Received %zu scans for submap1 and %zu scans for submap2.",
                submap1_scans.size(), submap2_scans.size());
    bool change_detected = changeDetector.changeDetection(submap1_scans, poses1, submap2_scans, poses2);
    if (change_detected) {
        changeDetector.filterChanges(this->changeManager, t2b, request.scene_index);
    }

    if (this->publishChangeList) {
        std::vector<Change> change_list = this->changeManager.get_change_list();

        // ---- Create ChangeList ----
        change_detection::msg::ChangeList positive_change_list_msg;
        positive_change_list_msg.header.stamp = this->now();
        positive_change_list_msg.header.frame_id = this->frame_id;
        positive_change_list_msg.is_positive.data = true;

        change_detection::msg::ChangeList negative_change_list_msg;
        negative_change_list_msg.header.stamp = this->now();
        negative_change_list_msg.header.frame_id = this->frame_id;
        negative_change_list_msg.is_positive.data = false;

        std::sort(change_list.begin(), change_list.end(),
            [](const Change& a, const Change& b) {
                return a.num_points > b.num_points;  // descending
            });

        for (int i=0; i<change_list.size(); i++) {

            Change change = change_list[i];

            pcl::PointCloud<PointType>::Ptr points = change.points;

            PointType center;
            center.x = 0.0;
            center.y = 0.0;
            center.z = 0.0;

            if (!points || points->empty()) {
                // handle empty cloud
                center.x = center.y = center.z = 0.0;
            }

            for (const auto& p : points->points) {
                center.x += p.x;
                center.y += p.y;
                center.z += p.z;
            }

            int n = points->points.size();
            center.x /= n;
            center.y /= n;
            center.z /= n;

            change_detection::msg::ChangeCluster cluster;

            // ---- Fill ChangeCluster ----
            cluster.cluster_center.x = center.x;    
            cluster.cluster_center.y = center.y;
            cluster.cluster_center.z = center.z;

            cluster.num_points = change.num_points;

            cluster.stamp = change.stamp;

            if(change.is_positive){
                positive_change_list_msg.changes.push_back(cluster);
            }else{
                negative_change_list_msg.changes.push_back(cluster);
            }
        }

        this->positive_change_list_pub->publish(positive_change_list_msg);
        this->negative_change_list_pub->publish(negative_change_list_msg);
    }
}

void ChangeDetectorNode::handleChangeManagerPublishChanges(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response
) {
    (void) request;
    sensor_msgs::msg::PointCloud2 cloud = changeManager.get_changes();
    this->change_manager_change_pub->publish(cloud);
    response->success = true;
    response->message = "Published change clusters.";
}

void ChangeDetectorNode::handlePublishSceneAtTime(
    const std::shared_ptr<change_detection::srv::PublishSceneAtTime::Request> request,
    std::shared_ptr<change_detection::srv::PublishSceneAtTime::Response> response
) {
    if (!request) {
        response->success = false;
        response->message = "Request was null.";
        return;
    }

    const int num_scans = request->num_scans > 0 ? request->num_scans : kDefaultPublishSceneScans;
    sensor_msgs::msg::PointCloud2 scene_cloud = changeManager.publish_environment_at(request->stamp, num_scans);
    this->change_manager_scene_pub->publish(scene_cloud);

    response->success = true;
    response->message = "Published stamped scene with " + std::to_string(num_scans) + " requested scans.";
}

void ChangeDetectorNode::handlePublishChangesBetweenTimes(
    const std::shared_ptr<change_detection::srv::PublishChangesBetweenTimes::Request> request,
    std::shared_ptr<change_detection::srv::PublishChangesBetweenTimes::Response> response
) {
    if (!request) {
        response->success = false;
        response->message = "Request was null.";
        return;
    }

    rclcpp::Time t1(request->t1);
    rclcpp::Time t2(request->t2);
    sensor_msgs::msg::PointCloud2 cloud = changeManager.get_changes_between_times(t1, t2);
    change_manager_changes_between_pub->publish(cloud);

    response->success = true;
    response->message = "Published changes between times.";
}

// Deterministic, well-separated RGB for a scene id via golden-ratio hue stepping
// (HSV with S=V=1), so consecutive scene ids don't land on similar hues.
static void sceneIdToColor(int32_t id, float& r, float& g, float& b) {
    float hue = std::fmod(id * 0.61803398875f, 1.0f);
    float h6 = hue * 6.0f;
    int sector = static_cast<int>(h6) % 6;
    float f = h6 - static_cast<int>(h6);
    float q = 1.0f - f;
    switch (sector) {
        case 0: r = 1.0f; g = f;    b = 0.0f; break;
        case 1: r = q;    g = 1.0f; b = 0.0f; break;
        case 2: r = 0.0f; g = 1.0f; b = f;    break;
        case 3: r = 0.0f; g = q;    b = 1.0f; break;
        case 4: r = f;    g = 0.0f; b = 1.0f; break;
        default: r = 1.0f; g = 0.0f; b = q;   break;
    }
}

static visualization_msgs::msg::Marker makeFilledHullMarker(
    const std::vector<Eigen::Vector2f>& hull,
    const std::string& frame_id,
    const rclcpp::Time& stamp,
    int32_t id)
{
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_id;
    m.header.stamp = stamp;

    m.ns = "scene";
    m.id = id;
    m.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;

    m.pose.orientation.w = 1.0;

    // Scale is ignored for TRIANGLE_LIST
    m.scale.x = m.scale.y = m.scale.z = 1.0;

    // Semi-transparent fill, distinct color per scene id
    sceneIdToColor(id, m.color.r, m.color.g, m.color.b);
    m.color.a = 0.5f;  // transparency

    if (hull.size() < 3)
        return m;

    // Fan triangulation: (0, i, i+1)
    for (size_t i = 1; i + 1 < hull.size(); ++i) {
        geometry_msgs::msg::Point p0, p1, p2;

        p0.x = hull[0].x(); p0.y = hull[0].y(); p0.z = 0.0;
        p1.x = hull[i].x(); p1.y = hull[i].y(); p1.z = 0.0;
        p2.x = hull[i + 1].x(); p2.y = hull[i + 1].y(); p2.z = 0.0;

        m.points.push_back(p0);
        m.points.push_back(p1);
        m.points.push_back(p2);
    }

    m.lifetime = rclcpp::Duration::from_seconds(0.0);
    return m;
}

void ChangeDetectorNode::publishScenes() {
    visualization_msgs::msg::MarkerArray scene_array;
    for (int i=0; i<scenes.size(); i++) {
        std::vector<Eigen::Vector2f> scene_hull = scenes[i].hull_vertices;
        auto marker = makeFilledHullMarker(scene_hull, this->frame_id, this->now(), i);
        scene_array.markers.push_back(marker);
    }
    scene_pub->publish(scene_array);
}

void ChangeDetectorNode::publishMaps() {
    pcl::PointCloud<PointType>::Ptr base_world = changeDetector.getBaseSubmap();
    pcl::PointCloud<PointType>::Ptr new_world = changeDetector.getNewSubmap();
    pcl::PointCloud<PointType>::Ptr pos_diff_world = changeDetector.get_intra_map_positive_diff();
    pcl::PointCloud<PointType>::Ptr neg_diff_world = changeDetector.get_intra_map_negative_diff();

    if (!base_world || !new_world || !pos_diff_world || !neg_diff_world) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                             "One or more point clouds are empty, skipping publication.");
        return;
    }

    const auto now = this->now();

    sensor_msgs::msg::PointCloud2 base_cloud;
    pcl::toROSMsg(*base_world, base_cloud);
    base_cloud.header.stamp = now;
    base_cloud.header.frame_id = this->frame_id;

    sensor_msgs::msg::PointCloud2 new_cloud;
    pcl::toROSMsg(*new_world, new_cloud);
    new_cloud.header.stamp = now;
    new_cloud.header.frame_id = this->frame_id;

    sensor_msgs::msg::PointCloud2 pos_diff_cloud;
    pcl::toROSMsg(*pos_diff_world, pos_diff_cloud);
    pos_diff_cloud.header.stamp = now;
    pos_diff_cloud.header.frame_id = this->frame_id;

    sensor_msgs::msg::PointCloud2 neg_diff_cloud;
    pcl::toROSMsg(*neg_diff_world, neg_diff_cloud);
    neg_diff_cloud.header.stamp = now;
    neg_diff_cloud.header.frame_id = this->frame_id;

    base_pub->publish(base_cloud);
    new_pub->publish(new_cloud);
    pos_diff_pub->publish(pos_diff_cloud);
    neg_diff_pub->publish(neg_diff_cloud);

    pcl::PointCloud<PointType>::Ptr base_ground_scans = changeDetector.getBaseGround();
    pcl::PointCloud<PointType>::Ptr new_ground_scans = changeDetector.getNewGround();

    sensor_msgs::msg::PointCloud2 base_ground;
    pcl::toROSMsg(*base_ground_scans, base_ground);
    base_ground.header.stamp = now;
    base_ground.header.frame_id = this->frame_id;
    this->ground_plane_base_pub_->publish(base_ground);

    sensor_msgs::msg::PointCloud2 new_ground;
    pcl::toROSMsg(*new_ground_scans, new_ground);
    new_ground.header.stamp = now;
    new_ground.header.frame_id = this->frame_id;
    this->ground_plane_new_pub_->publish(new_ground);

    if (this->printMapPubScreen) {
        RCLCPP_INFO(this->get_logger(), "Published point clouds to RViz.");
    }
}

void ChangeDetectorNode::saveMaps(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, 
                                  std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    pcl::PointCloud<PointType>::Ptr base_world = changeDetector.getBaseSubmap();
    pcl::PointCloud<PointType>::Ptr new_world = changeDetector.getNewSubmap();
    pcl::PointCloud<PointType>::Ptr pos_diff_world = changeDetector.get_intra_map_positive_diff();
    pcl::PointCloud<PointType>::Ptr neg_diff_world = changeDetector.get_intra_map_negative_diff();
    
    if (!base_world || !new_world || !pos_diff_world || !neg_diff_world ||
        base_world->empty() || new_world->empty()) {
        RCLCPP_WARN(this->get_logger(), "One or more point clouds are empty, skipping saving.");
        response->success = false;
        response->message = "One or more point clouds are empty; nothing saved.";
        return;
    }

    // savePCDFileBinary throws on empty clouds; the diff maps may legitimately be empty
    if (!pos_diff_world->empty()) {
        pcl::io::savePCDFileBinary(this->save_path + "pos_diff.pcd", *pos_diff_world);
    }
    if (!neg_diff_world->empty()) {
        pcl::io::savePCDFileBinary(this->save_path + "neg_diff.pcd", *neg_diff_world);
    }
    pcl::io::savePCDFileBinary(this->save_path + "base.pcd", *base_world);
    pcl::io::savePCDFileBinary(this->save_path + "new.pcd", *new_world);

    RCLCPP_INFO(this->get_logger(), "Saved point clouds to %s", save_path.c_str());
    response->success = true;
    response->message = "Saved point clouds to " + this->save_path;
}

int main(int argc, char **argv) {
  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

  rclcpp::init(argc, argv);
  auto node = std::make_shared<ChangeDetectorNode>();

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0; 
}
