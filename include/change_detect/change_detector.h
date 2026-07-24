/***********************************************************
 *                                                         *
 * Copyright (c)                                           *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: David Thorne, Brett T. Lopez                   *
 * Contact: {davidthorne, btlopez}@ucla.edu                *
 *                                                         *
 ***********************************************************/

#ifndef CHANGE_DETECT
#define CHANGE_DETECT

#include <util/util.h>
#include <ground_seg/GroundRemoval.h>
#include <change_manager/change_manager.h>

typedef std::pair<std::vector<pcl::PointCloud<PointType>::Ptr>, std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>>> SubmapType;

class ChangeDetector{
    public:

        ChangeDetector(); 

        double dist_thresh_lower;
        double dist_thresh_upper;
        double k_nearest_pts;

        double filter_dist_thresh_upper;
        double filter_k_nearest_pts;

        double sensor_fov_angle;
        double sensor_fov_range;

        double range_img_theta_step;
        double range_img_phi_step;

        double angle_range_start;
        double angle_range_end;        

        double thr_range_img_diff;

        bool printTiming;
        bool saveFullBaseMap;
        bool saveFullNewMap;
        double voxel_size;

        GroundRemoval g;

        bool changeDetection(std::vector<pcl::PointCloud<PointType>::Ptr> submap1_scans, 
                                     std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> poses1,
                                     std::vector<pcl::PointCloud<PointType>::Ptr> submap2_scans, 
                                     std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> poses2);

        void filterChanges(ChangeManager& changeManager, rclcpp::Time t2b, int scene_index);

        pcl::PointCloud<PointType>::Ptr get_intra_map_negative_diff(){
            return intraMapNegDiff;
        }

        pcl::PointCloud<PointType>::Ptr get_intra_map_positive_diff(){
            return intraMapPosDiff;
        }

        pcl::PointCloud<PointType>::Ptr getBaseSubmap(){
            return baseSubmap;
        }

        pcl::PointCloud<PointType>::Ptr getNewSubmap(){
            return newSubmap;
        }

        pcl::PointCloud<PointType>::Ptr getBaseGround(){
            return baseGround;
        } // delete
        pcl::PointCloud<PointType>::Ptr getNewGround(){
            return newGround;
        } // delete

    protected:
        
        void createDiffMap(pcl::PointCloud<PointType>::Ptr& base_map, const pcl::PointCloud<PointType>::Ptr& new_map, const pcl::PointCloud<PointType>::Ptr& diff_map, double dist_thresh_lower, double k_nearest_pts, double dist_thresh_upper=99, pcl::PointCloud<PointType>::Ptr auxiliary_new_map=nullptr, bool use_parallelization=true, double* tree_build_time_ms=nullptr, double* tree_lookup_time_ms=nullptr);

        void filterOutNoiseMap(pcl::PointCloud<PointType>::Ptr map, int filter_k_nearest_pts, double filter_dist_thresh_upper);

        void stitchMap(std::vector<pcl::PointCloud<PointType>::Ptr>& keyframes, const pcl::PointCloud<PointType>::Ptr& map);

        void checkSensorFOVDiffMaps(SubmapType baseMapKeyframes, pcl::PointCloud<PointType>::Ptr diff_map, double angle_range_start=0, double angle_range_end=360);

        void convertToFOV(pcl::PointCloud<PointType>::Ptr map, std::pair<Eigen::Vector3f, Eigen::Quaternionf> pose, double angle_range_start=0, double angle_range_end=360);

        void getRangeMap(pcl::PointCloud<PointType>::Ptr cloud, Eigen::Vector3f trans_pose, Eigen::Quaternionf trans_quat, std::vector<std::vector<double>>& rangeImg, std::vector<std::vector<int>>& rangeImgIdxs, double angle_range_start=0, double angle_range_end=360);

        std::mutex mtx;

        int num_threads_;

        pcl::PointCloud<PointType>::Ptr intraMapPosDiff;
        pcl::PointCloud<PointType>::Ptr intraMapNegDiff;
        pcl::PointCloud<PointType>::Ptr baseSubmap;
        pcl::PointCloud<PointType>::Ptr newSubmap;

        pcl::PointCloud<PointType>::Ptr tempPosDiff;
        pcl::PointCloud<PointType>::Ptr tempNegDiff;

        GroundRemoval g_base;
        GroundRemoval g_new;

        // Centers of the local frames the ground planes in g_base / g_new were fit in
        Eigen::Vector3f base_ground_center_ = Eigen::Vector3f::Zero();
        Eigen::Vector3f new_ground_center_ = Eigen::Vector3f::Zero();

        pcl::PointCloud<PointType>::Ptr baseGround; // delete
        pcl::PointCloud<PointType>::Ptr newGround;

        // Debug timings
        double avg_ground_removal_time = 0;
        double avg_diff_map_creation_time = 0;
        double avg_fov_check_time = 0;
        double avg_cluster_filter_time = 0;
        double avg_noise_filter_time = 0;
        int change_calls = 0;

};

#endif
