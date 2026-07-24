#include <change_detect/change_detector.h>
#include <change_manager/change_manager.h>
#include <util/SortedFeatureList.h>

#include <condition_variable>
#include <mutex>
#include <queue>
#include <thread>

#include "std_srvs/srv/trigger.hpp"
#include "change_detection/srv/publish_scene_at_time.hpp"
#include "change_detection/srv/publish_changes_between_times.hpp"

#include "change_detection/msg/change_cluster.hpp"
#include "change_detection/msg/change_list.hpp"

class ChangeDetectorNode : public rclcpp::Node {
    public:
        ChangeDetectorNode();
        ~ChangeDetectorNode() override;

    private:
        struct ChangeDetectionRequest {
            int scene_index = -1;
            std::vector<Eigen::Vector2f> scene_hull;
            Eigen::Vector2f center = Eigen::Vector2f::Zero();
            rclcpp::Time past_init_time;
            rclcpp::Time past_last_time;
            rclcpp::Time recent_init_time;
            rclcpp::Time recent_last_time;
            float area = 0;
            float diam = 0;
        };

        void callbackPose(const change_detection::msg::OptmapPose::SharedPtr msg);
        void callbackDescriptor(const change_detection::msg::Descriptor::SharedPtr msg);
        void publishScenes();
        void publishMaps();
        void saveMaps(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        void processFeature();

        std::vector<int> inPastScene(Eigen::Vector3f const pose);
        void startNewSession(const char* source);
        bool enqueueChangeDetection(int scene_index);
        void processChangeDetectionQueue();
        void triggerChangeDetection(const ChangeDetectionRequest& request);

        void handleChangeManagerPublishChanges(
            const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
            std::shared_ptr<std_srvs::srv::Trigger::Response> response
        );
        void handlePublishSceneAtTime(
            const std::shared_ptr<change_detection::srv::PublishSceneAtTime::Request> request,
            std::shared_ptr<change_detection::srv::PublishSceneAtTime::Response> response
        );
        void handlePublishChangesBetweenTimes(
            const std::shared_ptr<change_detection::srv::PublishChangesBetweenTimes::Request> request,
            std::shared_ptr<change_detection::srv::PublishChangesBetweenTimes::Response> response
        );

        void getParams();

        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr base_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pos_diff_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr neg_diff_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_plane_base_pub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_plane_new_pub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr new_pub;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr change_manager_change_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr change_manager_scene_pub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr change_manager_changes_between_pub;
        rclcpp::Publisher<change_detection::msg::ChangeList>::SharedPtr positive_change_list_pub;
        rclcpp::Publisher<change_detection::msg::ChangeList>::SharedPtr negative_change_list_pub;

        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_manager_publish_changes_srv;
        rclcpp::Service<change_detection::srv::PublishSceneAtTime>::SharedPtr change_manager_publish_scene_srv;
        rclcpp::Service<change_detection::srv::PublishChangesBetweenTimes>::SharedPtr change_manager_changes_between_srv;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_manager_save_maps_srv;

        rclcpp::TimerBase::SharedPtr publish_timer;

        ChangeDetector changeDetector;
        ChangeManager changeManager;
        SortedFeatureList featureList;

        rclcpp::Subscription<change_detection::msg::OptmapPose>::SharedPtr poseSub;
        rclcpp::Subscription<change_detection::msg::Descriptor>::SharedPtr descSub;

        std::thread change_detection_worker_thread;
        std::queue<ChangeDetectionRequest> change_detection_queue;
        std::mutex change_detection_queue_mutex;
        std::condition_variable change_detection_queue_cv;
        bool change_detection_worker_active = false;

        std::vector<Eigen::Vector3f> trajectory;        // Stores trajectory points
        std::vector<rclcpp::Time> trajectory_stamps;    // Stores corresponding timestamps
        std::vector<float> trajectory_distances;        // Stores distances along the trajectory

        struct Scene {
            std::vector<Eigen::Vector2f> hull_vertices;
            std::vector<Eigen::Vector3f> scan_poses;
            std::vector<Eigen::VectorXf> scan_descriptors;
            Eigen::Vector2f center = Eigen::Vector2f::Zero();
            rclcpp::Time past_init_time;
            rclcpp::Time past_last_time;
            rclcpp::Time recent_init_time;
            rclcpp::Time recent_last_time;
            float area = 0;
            float diam = 0;
            int session_id = 0;
        };
        std::vector<Scene> scenes;
        Scene cur_scene;
        float cur_desc_diff;

        std::vector<int> in_scenes;
        bool making_scene;

        // Multi-session mode: scenes made before a session boundary are the only
        // valid change-detection bases; detection runs only across a boundary.
        bool multiSessionEnable;
        double autoTriggerTimeJump;
        int current_session = 0;
        rclcpp::Time last_pose_stamp;
        bool has_last_pose_stamp = false;

        float max_scene_area;
        float max_scene_diameter;
        float max_scene_desc_diff;
        double submap_scaling;
        double size_inflation;

        std::string save_path;
        bool publishChangeList;
        bool printMapPubScreen;
        bool printTiming;
        bool printDebug;
        std::chrono::duration<double> map_pub_timer;

        // Debug timings
        double avg_total_change_detection_time = 0;
        double avg_optmap_time = 0;
        int change_calls = 0;

        std::string frame_id;        

};
