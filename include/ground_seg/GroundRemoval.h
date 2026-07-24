#include <util/util.h>

class GroundRemoval{
    public:

        GroundRemoval();

        int n_segments = 10;
        int n_bins = 8;
        double r_max = 50;
        double r_max_base = 50;
        double r_min = 1;

        double lowest_z_val = -1.0;

        double thr_elevation = 1;
        double thr_uprightness = 0.707;
        double thr_dist = 0.1;

        int num_seed_points = 20;
        int num_iter = 3;
        double thr_seeds = 0.1;

        int min_points = 5;

        double plane_sim_thresh = 2.2;
        double plane_dist_thresh = 2.0;
        
        void set_input_map(pcl::PointCloud<PointType>::Ptr map);
        pcl::PointCloud<PointType>::Ptr get_ground_points();
        pcl::PointCloud<PointType>::Ptr get_non_ground_points();
        void segment(); //public func handles back end creating of ground and non-ground pcl

        bool BhatFilter(pcl::PointCloud<PointType> &cloud);

    private:

        struct PCAFeature {
            Eigen::Vector3f principal_;
            Eigen::Vector3f normal_;
            Eigen::Vector3f singular_values_;
            Eigen::Vector3f mean_;
            Eigen::Matrix3f covariance_;
            float    d_ = 0;
            float    th_dist_d_ = 0;
            float    linearity_ = 0;
            float    planarity_ = 0;
            float    condition_num_ = 0;
            // 0 marks a bin whose ground plane was never estimated
            int      num_ground_points_ = 0;
    };       

        void propogate_seg_array(); // fills in seg_array with points per bin, segment, seg_array (also records min_z_per bin) (parallel for loop(adds results to seg_array/min_z at the end))

        void model_ground(); 
        
        void extract_bin_ground(pcl::PointCloud<PointType> src,
            int seg, int bin,
            pcl::PointCloud<PointType> &ground,
            pcl::PointCloud<PointType> &non_ground);

        void extract_initial_seeds(pcl::PointCloud<PointType> &p,
            pcl::PointCloud<PointType> &init_seeds);

        void estimate_plane(pcl::PointCloud<PointType> &ground, PCAFeature& feat);

        pcl::PointCloud<PointType>::Ptr map;
        pcl::PointCloud<PointType>::Ptr ground_points;
        pcl::PointCloud<PointType>::Ptr non_ground_points;
        std::vector<std::vector<pcl::PointCloud<PointType>>> seg_array;
        std::vector<std::vector<PCAFeature>> ground_feature_array;

};