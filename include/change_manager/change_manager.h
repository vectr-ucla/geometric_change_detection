#ifndef CHANGE_MANAGER
#define CHANGE_MANAGER 

#include <util/util.h>

/**
 * Cluster of points representing an object's change (ex: chair, suitcase)
 */
struct Change {
    pcl::PointCloud<PointType>::Ptr points;
    int num_points;
    rclcpp::Time stamp; // Time when change was detected
    int scene_index; // Index of scene where change occured
    bool is_positive; // Whether the change is positive or negative
    
    Change(
        pcl::PointCloud<PointType>::Ptr points,
        rclcpp::Time time,
        int index,
        bool is_positive
    ) :
      points(points),
      stamp(time),
      num_points(points->size()),
      scene_index(index),
      is_positive(is_positive)
    {}
};

class ChangeManager {
    public:
        ChangeManager(rclcpp::Node* parent_node = nullptr);

        void set_parent_node(rclcpp::Node* parent_node);
        void set_size_inflation(float inflation) { this->size_inflation = inflation; }

        double cluster_distance;
        int min_cluster_size;
        double removal_epsilon;
        float size_inflation;

        // Cluster map and add new change objects to the managed list
        void add_changes(
            pcl::PointCloud<PointType>::Ptr points,
            rclcpp::Time time,
            int scene_index,
            bool is_positive
        );

        // Return visual of scene at particular inputted time
        sensor_msgs::msg::PointCloud2 publish_environment_at(builtin_interfaces::msg::Time, int num_scans);

        // Get pointcloud of all stored changes
        sensor_msgs::msg::PointCloud2 get_changes();

        // Get pointcloud of all stored changes between two times
        sensor_msgs::msg::PointCloud2 get_changes_between_times(rclcpp::Time t1, rclcpp::Time t2);

        // Fetch an OptMap submap for the scene hull over [t1, t2] and apply all known
        // negative changes in that window, yielding the scene as it existed at t2
        bool get_scene_at(
            rclcpp::Time t1, rclcpp::Time t2, const std::vector<Eigen::Vector2f>& scene_hull, int num_scans, const std::string& label,
            std::vector<pcl::PointCloud<PointType>::Ptr>& submap_scans, std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>>& poses);

        const std::vector<Change>& get_change_list() const {
            return change_list;
        }

        int get_num_changes() {
            return change_list.size();
        }

        void delete_change(int index) {
            if (index < 0 || index >= static_cast<int>(change_list.size())) {
                RCLCPP_ERROR(this->parent_node->get_logger(), "Invalid change index for deletion.");
                return;
            }
            change_list.erase(change_list.begin() + index);
        }

        std::string frame_id;

    private:
        // Vector of Change objects
        std::vector<Change> change_list;

        // How long publish_scene_at() waits for optmap service to respond
        std::chrono::seconds optmap_service_timeout;

        // Radius of publish_scene_at() optmap call (effectively infinity)
        float optmap_service_radius;

        rclcpp::Node* parent_node = nullptr;
        rclcpp::Client<change_detection::srv::OptmapHull>::SharedPtr optmap_client_;
        rclcpp::CallbackGroup::SharedPtr optmap_client_group_;

        bool ensure_optmap_client();

        // Core OptMap request: vertices + radius define the spatial constraint
        // (a single vertex acts as a ball query), [t1, t2] the temporal one
        bool query_optmap(
            const std::vector<Eigen::Vector2f>& vertices, float radius, rclcpp::Time t1, rclcpp::Time t2, int num_scans, const std::string& label,
            std::vector<pcl::PointCloud<PointType>::Ptr>& output_scans, std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>>& output_poses);

        // Remove points of negative changes stamped within [t1, t2] from the scans
        void apply_negative_changes(
            std::vector<pcl::PointCloud<PointType>::Ptr>& scans, rclcpp::Time t1, rclcpp::Time t2);
};
#endif
