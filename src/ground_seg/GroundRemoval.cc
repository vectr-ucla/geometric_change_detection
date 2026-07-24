#include "ground_seg/GroundRemoval.h"

namespace {
const rclcpp::Logger GroundLogger = rclcpp::get_logger("ground_removal");
}

#include <memory>

GroundRemoval::GroundRemoval(){
}

void GroundRemoval::segment(){

    ground_points = std::make_shared<pcl::PointCloud<PointType>>();
    non_ground_points = std::make_shared<pcl::PointCloud<PointType>>();

    this->model_ground();

    seg_array.clear();

}

void GroundRemoval::model_ground(){
    this->propogate_seg_array();

    // #pragma omp parallel for num_threads(num_threads_)
    for(int i=0;i<seg_array.size();i++){
        for(int j=0;j<seg_array[i].size();j++){
            pcl::PointCloud<PointType> ground_temp;
            pcl::PointCloud<PointType> non_ground_temp;

            extract_bin_ground(seg_array[i][j], i, j, ground_temp, non_ground_temp);
            
            // mtx.lock();
            (*ground_points) += ground_temp;
            (*non_ground_points) += non_ground_temp;
            // mtx.unlock();
        }
    }
}

void GroundRemoval::extract_bin_ground(pcl::PointCloud<PointType> src,
            int seg, int bin, 
            pcl::PointCloud<PointType> &ground,
            pcl::PointCloud<PointType> &non_ground){

    if (src.points.size() > min_points) {
        pcl::PointCloud<PointType> ground_tmp;

        extract_initial_seeds(src, ground_tmp); 

        PCAFeature feat; // PCA describes the predicted ground plane
        for(int i=0;i<num_iter;i++){
            
            estimate_plane(ground_tmp, feat);

            ground_tmp.clear();

            int N = src.points.size();

            //pointcloud to matrix
            Eigen::MatrixXf points(N, 3);
            int j = 0;
            for (auto &p:src.points) {
                points.row(j++) = p.getVector3fMap();
            }

            // ground plane model
            Eigen::VectorXf result = points * feat.normal_; // Distance from ground plane for all points

            // threshold filter
            for (int r = 0; r < N; r++) {
                if (i < num_iter - 1) {
                    if (result[r] < feat.th_dist_d_) {
                        ground_tmp.points.emplace_back(src[r]);
                    }
                } else { // Final stage
                    
                    if (result[r] < feat.th_dist_d_) {
                        ground.points.emplace_back(src[r]);
                    } else {
                        non_ground.points.emplace_back(src[r]);
                    }
                }
            }   
        }

        ground_feature_array[seg][bin] = feat; // Save ground plane estimate

        //verify plane checking here
        double z_vec       = abs(feat.normal_(2));
        double z_elevation = feat.mean_(2);
        
        if(z_vec < thr_uprightness || z_elevation > thr_elevation){
        // if(false){

            // std::cout<<"Problem with uprightness or elevation"<<std::endl;

            ground.points.clear();
            non_ground.points.clear();

            non_ground += src;
            // std::cout<<"Normal "<< feat.normal_<<std::endl;
            // std::cout<<"dist "<< feat.d_<<std::endl;
        }else{
            // std::cout<<"Normal "<< feat.normal_<<std::endl;
            // std::cout<<"dist "<< feat.d_<<std::endl;
        }
        
    }else{
        // std::cout<<"Doesn't meet min points"<<std::endl;

        ground += src;
    }

}

bool point_z_comp(PointType a, PointType b){
    return a.z < b.z;
}

void GroundRemoval::extract_initial_seeds(pcl::PointCloud<PointType> &p,
    pcl::PointCloud<PointType> &init_seeds){
    // Take seed points with z-values close to the mode of the set

    init_seeds.points.clear();
    if (p.points.size() < num_seed_points) {
        init_seeds = p;
        return;
    }

    double sum = 0;
    int count = 0;

    std::sort(p.points.begin(), p.points.end(), point_z_comp);

    for(int i=0;i<p.points.size() && count < num_seed_points;i++){
        if(p[i].z>lowest_z_val){
            // init_seeds.points.push_back(p[i]);
            sum += p[i].z;
            count++;
        }
    }

    double mean_height = 0;
    if(count!=0){
        mean_height = sum/count;
    }else{
        return;
    }

    for(int i=0;i<p.points.size();i++){
        if(p[i].z>lowest_z_val && p[i].z<mean_height + thr_seeds){
            init_seeds.points.push_back(p[i]);
        }
    }
}

void GroundRemoval::estimate_plane(pcl::PointCloud<PointType> &ground, PCAFeature& feat){
    Eigen::Vector4f pc_mean;
    Eigen::Matrix3f cov;
    pcl::computeMeanAndCovarianceMatrix(ground, cov, pc_mean);
    feat.covariance_ = cov;

    // Singular Value Decomposition: SVD
    Eigen::JacobiSVD<Eigen::MatrixXf> svd(cov, Eigen::DecompositionOptions::ComputeFullU);
    feat.singular_values_ = svd.singularValues();

    feat.linearity_ = ( feat.singular_values_(0) - feat.singular_values_(1) ) / feat.singular_values_(0);
    feat.planarity_ = ( feat.singular_values_(1) - feat.singular_values_(2) ) / feat.singular_values_(0);
    feat.condition_num_ = feat.singular_values_(2) / feat.singular_values_(0);

    // use the least singular vector as normal
    feat.normal_ = (svd.matrixU().col(2));
    if (feat.normal_(2) < 0) { // z-direction of the normal vector should be positive
        feat.normal_ = -feat.normal_;
    }
    // mean ground seeds value
    feat.mean_ = pc_mean.head<3>();

    // according to normal.T*[x,y,z] = -d
    feat.d_ = -(feat.normal_.transpose() * feat.mean_)(0, 0);
    feat.th_dist_d_ = thr_dist - feat.d_;

    feat.num_ground_points_ = ground.points.size();
}

void GroundRemoval::propogate_seg_array(){

    seg_array = std::vector<std::vector<pcl::PointCloud<PointType>>>(n_segments, std::vector<pcl::PointCloud<PointType>>(n_bins));
    ground_feature_array = std::vector<std::vector<PCAFeature>>(n_segments, std::vector<PCAFeature>(n_bins));

    std::vector<std::vector<pcl::PointCloud<PointType>>> seg_array_temp(n_segments, std::vector<pcl::PointCloud<PointType>>(n_bins));
    for (int i = 0; i < map->size(); i++) {

        auto point = (map->points)[i];

        double x = point.x;
        double y = point.y;
        double z = point.z;

        double radius = sqrt(x*x + y*y);

        int segment_index = floor((atan2(y, x)+M_PI)/(2*M_PI/n_segments));

        int bin_index = floor((radius-r_min)/((r_max-r_min)/n_bins));

        // std::cout<<(atan2(y, x)+M_PI)/(2*M_PI/n_segments)<<" "<<segment_index<< " "<<bin_index<<std::endl;

        if(segment_index<n_segments && bin_index<n_bins && bin_index>=0)
            seg_array_temp[segment_index][bin_index].points.emplace_back((*map)[i]);
        else {
            // std::cout<<"Dumping Point"<<std::endl;
            non_ground_points->points.emplace_back((*map)[i]);
        }
    }

    for(int i=0;i<seg_array.size();i++){
        for(int j=0;j<seg_array[i].size();j++){
            seg_array[i][j] += seg_array_temp[i][j];
        }
    }
}

void GroundRemoval::set_input_map(pcl::PointCloud<PointType>::Ptr map){
    this->map = map;
}

pcl::PointCloud<PointType>::Ptr GroundRemoval::get_ground_points(){
    return ground_points;
}

pcl::PointCloud<PointType>::Ptr GroundRemoval::get_non_ground_points(){
    return non_ground_points;
}   

Eigen::Matrix3f normalizeCovariance(const Eigen::Matrix3f& covariance)
{
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
    Eigen::Vector3f eigenvalues  = solver.eigenvalues();
    Eigen::Matrix3f eigenvectors = solver.eigenvectors();

    // Normalize so the largest eigenvalue is 1, then squash the smallest
    eigenvalues /= eigenvalues(2);
    eigenvalues(0) = 1e-3f;

    return eigenvectors * eigenvalues.asDiagonal() * eigenvectors.transpose();
}

bool GroundRemoval::BhatFilter(pcl::PointCloud<PointType> &cloud) {
    // cloud is in global coordinates, find the average coordinate then return the mahalanobis distance
    // to the nearest ground plane bin. Return true if object should be filtered out

    Eigen::Vector4f pc_mean;
    Eigen::Matrix3f cov;
    pcl::computeMeanAndCovarianceMatrix(cloud, cov, pc_mean);
    Eigen::Vector3f avg = pc_mean.head<3>();

    // Find indices of bin
    double x = avg.x();
    double y = avg.y();
    double radius = sqrt(x*x + y*y);

    int segment_index = floor((atan2(y, x)+M_PI)/(2*M_PI/n_segments));
    int bin_index = floor((radius-r_min)/((r_max-r_min)/n_bins));

    if (segment_index < 0 || segment_index >= n_segments || bin_index < 0 || bin_index >= n_bins) {
        // No ground estimate available for this location; keep the change
        return false;
    }

    PCAFeature feat = ground_feature_array[segment_index][bin_index];
    Eigen::Vector3f ground_mean = feat.mean_;
    Eigen::Matrix3f ground_cov = feat.covariance_;
    Eigen::Vector3f ground_normal = feat.normal_;

    if (feat.num_ground_points_ < 3) {
        return false;
    }

    // normalize covariances
    cov = normalizeCovariance(cov);
    ground_cov = normalizeCovariance(ground_cov);
    
    // bd1 is covariance similarity from Bhattacharyya distance, bd2 is the distance along the normal vector
    double bd1 = log(((cov + ground_cov)/2).determinant() / sqrt(cov.determinant() * ground_cov.determinant()));
    double bd2 = abs((avg - ground_mean).dot(ground_normal));

    // RCLCPP_INFO(GroundLogger, "BhatFilter: change position (xyz) %f %f %f, bd1 %f, bd2 %f", avg.x(), avg.y(), avg.z(), bd1, bd2);

    if (bd1 < this->plane_sim_thresh) {
        // planes are similar
        if (bd2 < this->plane_dist_thresh) {
            // points are close to plane
            return true;
        }
    }
    return false;
}
