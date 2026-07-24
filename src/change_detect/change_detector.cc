#include <change_detect/change_detector.h>

namespace {
const rclcpp::Logger kDetectorLogger = rclcpp::get_logger("change_detector");
}

ChangeDetector::ChangeDetector() {
    this->num_threads_ = omp_get_max_threads();
    // this->num_threads_ = 2; // If running alongside other processes
    
    pcl::PointCloud<PointType>::Ptr pos_diff(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr neg_diff(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr baseSubmap(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr newSubmap(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr baseGround(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr newGround(std::make_shared<pcl::PointCloud<PointType>>());

    this->intraMapPosDiff = pos_diff;
    this->intraMapNegDiff = neg_diff;
    this->baseSubmap = baseSubmap;
    this->newSubmap = newSubmap;    
    this->baseGround = baseGround;
    this->newGround = newGround;
}

bool ChangeDetector::changeDetection(std::vector<pcl::PointCloud<PointType>::Ptr> submap1_scans,
    std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> poses1,
    std::vector<pcl::PointCloud<PointType>::Ptr> submap2_scans,
    std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> poses2) {
    // Compute the changes between submaps 1 and 2. Pointclouds should be in global coordinates

    std::vector<pcl::PointCloud<PointType>::Ptr> submap1_scans_original = submap1_scans;
    std::vector<pcl::PointCloud<PointType>::Ptr> submap2_scans_original = submap2_scans;

    pcl::PointCloud<PointType>::Ptr pos_diff(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr neg_diff(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr baseSubmap(std::make_shared<pcl::PointCloud<PointType>>());
    pcl::PointCloud<PointType>::Ptr newSubmap(std::make_shared<pcl::PointCloud<PointType>>());

    pcl::PointCloud<PointType>::Ptr ground_base(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr ground_new(new pcl::PointCloud<PointType>());
    
    if (submap1_scans.empty() || submap2_scans.empty() || poses1.empty() || poses2.empty()) {
        RCLCPP_ERROR(kDetectorLogger, "One or both submaps are empty or have missing poses. Skipping change detection.");
        return false;
    }
    change_calls++;

    auto change_start_time = std::chrono::steady_clock::now();
    auto change_stitch_time = std::chrono::steady_clock::now();

    change_start_time = std::chrono::steady_clock::now();

    stitchMap(submap1_scans, baseSubmap);
    stitchMap(submap2_scans, newSubmap);

    baseSubmap->erase(std::remove_if(baseSubmap->begin(), baseSubmap->end(),
        [](const PointType& p) { return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z); }),
        baseSubmap->end());
    newSubmap->erase(std::remove_if(newSubmap->begin(), newSubmap->end(),
        [](const PointType& p) { return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z); }),
        newSubmap->end());

    change_stitch_time = std::chrono::steady_clock::now();

    auto ground_start_time = std::chrono::steady_clock::now();

    // Find the average xyz coordinate of each submap
    Eigen::Vector3f base_center(0.0f, 0.0f, 0.0f);
    Eigen::Vector3f new_center(0.0f, 0.0f, 0.0f);
    float ax = 0, ay = 0, az = 0;
    float count = 0;
    for (int i=0; i<baseSubmap->size(); i++) {
        ax += (*baseSubmap)[i].x;
        ay += (*baseSubmap)[i].y;
        az += (*baseSubmap)[i].z;
        count++;
    }
    base_center[0] = ax / count;
    base_center[1] = ay / count;
    base_center[2] = az / count;

    ax = 0; ay = 0; az = 0; count = 0;
    for (int i=0; i<newSubmap->size(); i++) {
        ax += (*newSubmap)[i].x;
        ay += (*newSubmap)[i].y;
        az += (*newSubmap)[i].z;
        count++;
    }
    new_center[0] = ax / count;
    new_center[1] = ay / count;
    new_center[2] = az / count;

    // Construct a transformation from the origin to the center xyz coordinate (identity rotation)
    Eigen::Affine3f base_transform = Eigen::Affine3f::Identity();
    base_transform.translation() = base_center;
    Eigen::Affine3f new_transform = Eigen::Affine3f::Identity();
    new_transform.translation() = new_center;

    // Put the submaps in local coordinates using the inverse transform to the center
    pcl::PointCloud<PointType>::Ptr base_local(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr new_local(new pcl::PointCloud<PointType>());
    pcl::transformPointCloud(*baseSubmap, *base_local, base_transform.inverse());
    pcl::transformPointCloud(*newSubmap, *new_local, new_transform.inverse());

    // Run ground removal on the submaps
    this->g_base = this->g;
    g_base.set_input_map(base_local);
    g_base.segment();
    pcl::PointCloud<PointType>::Ptr base_non_ground = g_base.get_non_ground_points();
    pcl::PointCloud<PointType>::Ptr base_ground = g_base.get_ground_points(); // delete

    this->g_new = this->g;
    g_new.set_input_map(new_local);
    g_new.segment();
    pcl::PointCloud<PointType>::Ptr new_non_ground = g_new.get_non_ground_points();
    pcl::PointCloud<PointType>::Ptr new_ground = g_new.get_ground_points(); // delete

    // Transform the points back to world coordinates using the center transform
    pcl::transformPointCloud(*base_non_ground, *base_non_ground, base_transform);
    pcl::transformPointCloud(*base_ground, *base_ground, base_transform); // delete
    pcl::transformPointCloud(*new_non_ground, *new_non_ground, new_transform);
    pcl::transformPointCloud(*new_ground, *new_ground, new_transform); // delete

    // Update the submaps with non-ground points
    baseSubmap = base_non_ground;
    newSubmap = new_non_ground;
    ground_base = base_ground;
    ground_new = new_ground;

    // The ground plane estimates in g_base / g_new live in the centered local frames;
    // keep the centers so BhatFilter inputs can be moved into the same frames
    this->base_ground_center_ = base_center;
    this->new_ground_center_ = new_center;

    auto ground_end_time = std::chrono::steady_clock::now();
    double ground_time = std::chrono::duration<double, std::milli>(ground_end_time - ground_start_time).count();
    if (change_calls == 1) {
        avg_ground_removal_time = ground_time;
    }
    else {
        avg_ground_removal_time = (avg_ground_removal_time * (change_calls - 1)) + ground_time;
        avg_ground_removal_time /= change_calls;
    }
    if (this->printTiming) {
        std::cout << "Ground Time: " << ground_time << " ms" << std::endl;
        std::cout << "Average Ground Time: " << avg_ground_removal_time << " ms" << std::endl;
    }

    double total_tree_build_time = 0.0;
    double total_tree_lookup_time = 0.0;
    auto run_diff_map = [this, &total_tree_build_time, &total_tree_lookup_time](
        pcl::PointCloud<PointType>::Ptr& base_map,
        pcl::PointCloud<PointType>::Ptr& new_map,
        pcl::PointCloud<PointType>::Ptr& diff_map,
        double dist_thresh_lower,
        double k_nearest_pts,
        double dist_thresh_upper) {
        double tree_build_time = 0.0;
        double tree_lookup_time = 0.0;
        createDiffMap(base_map, new_map, diff_map, dist_thresh_lower, k_nearest_pts, dist_thresh_upper, nullptr, true, &tree_build_time, &tree_lookup_time);
        total_tree_build_time += tree_build_time;
        total_tree_lookup_time += tree_lookup_time;
    };

    run_diff_map(baseSubmap, newSubmap, pos_diff, dist_thresh_lower, k_nearest_pts, dist_thresh_upper);
    run_diff_map(newSubmap, baseSubmap, neg_diff, dist_thresh_lower, k_nearest_pts, dist_thresh_upper);

    auto change_end_time = std::chrono::steady_clock::now();
    double change_time = std::chrono::duration<double, std::milli>(change_end_time - change_start_time).count();
    double stitch_time = std::chrono::duration<double, std::milli>(change_stitch_time - change_start_time).count();
    if (change_calls == 1) {
        avg_diff_map_creation_time = change_time;
    }
    else {
        avg_diff_map_creation_time = (avg_diff_map_creation_time * (change_calls - 1)) + change_time;
        avg_diff_map_creation_time /= change_calls;
    }
    if (this->printTiming) {
        std::cout << "Change Time: " << change_time << " ms" << std::endl;
        std::cout << "Stitch Time: " << stitch_time << " ms" << std::endl;
        std::cout << "Tree Build Time: " << total_tree_build_time << " ms" << std::endl;
        std::cout << "Tree Lookup Time: " << total_tree_lookup_time << " ms" << std::endl;
        std::cout << "Average Change Time: " << avg_diff_map_creation_time << " ms" << std::endl;
    }

    auto fov_start_time = std::chrono::steady_clock::now();

    checkSensorFOVDiffMaps(std::make_pair(submap1_scans_original, poses1), pos_diff, angle_range_start, angle_range_end);
    checkSensorFOVDiffMaps(std::make_pair(submap2_scans_original, poses2), neg_diff, angle_range_start, angle_range_end);

    auto fov_end_time = std::chrono::steady_clock::now();
    double fov_time = std::chrono::duration<double, std::milli>(fov_end_time - fov_start_time).count();
    if (change_calls == 1) {
        avg_fov_check_time = fov_time;
    }
    else {
        avg_fov_check_time = (avg_fov_check_time * (change_calls - 1)) + fov_time;
        avg_fov_check_time /= change_calls;
    }
    if (this->printTiming) {
        std::cout << "FOV Check Time: " << fov_time << " ms" << std::endl;
        std::cout << "Average FOV Check Time: " << avg_fov_check_time << " ms" << std::endl;
    }

    tempPosDiff = pos_diff;
    tempNegDiff = neg_diff;

    this->baseGround = ground_base;
    this->newGround = ground_new;

    if (saveFullBaseMap) {
        *(this->baseSubmap) += *baseSubmap;
        *(this->baseSubmap) += *ground_base;
    }
    else {
        this->baseSubmap = baseSubmap;
        *(this->baseSubmap) += *ground_base;
    }

    if (saveFullNewMap) {
        *(this->newSubmap) += *newSubmap;
        *(this->newSubmap) += *ground_new;
    }
    else {
        this->newSubmap = newSubmap;
        *(this->newSubmap) += *ground_new;
    }

    if (this->voxel_size > 0.1) {
        pcl::VoxelGrid<PointType> vg;
        vg.setLeafSize(this->voxel_size, this->voxel_size, this->voxel_size);
        vg.setInputCloud(this->baseSubmap);
        vg.filter(*(this->baseSubmap));
        vg.setInputCloud(this->newSubmap);
        vg.filter(*(this->newSubmap));
    }
    
    // Proceed to filtering if either diff map has candidates; a scene with only
    // positive (or only negative) changes is still a detection
    if (pos_diff->empty() && neg_diff->empty()) {
        return false;
    }
    else {
        return true;
    }
}

void ChangeDetector::stitchMap(std::vector<pcl::PointCloud<PointType>::Ptr>& keyframes, const pcl::PointCloud<PointType>::Ptr& map){
    map->clear();

    std::size_t total_points = 0;
    bool is_dense = true;
    for (const auto& keyframe : keyframes) {
        if (!keyframe) {
            continue;
        }
        total_points += keyframe->size();
        is_dense = is_dense && keyframe->is_dense;
    }

    map->points.reserve(total_points);
    for (const auto& keyframe : keyframes) {
        if (!keyframe || keyframe->empty()) {
            continue;
        }
        map->points.insert(map->points.end(), keyframe->points.begin(), keyframe->points.end());
    }
}

void ChangeDetector::createDiffMap(pcl::PointCloud<PointType>::Ptr& base_map, const pcl::PointCloud<PointType>::Ptr& new_map, const pcl::PointCloud<PointType>::Ptr& diff_map, double dist_thresh_lower, double k_nearest_pts, double dist_thresh_upper, pcl::PointCloud<PointType>::Ptr auxiliary_new_map, bool use_parallelization, double* tree_build_time_ms, double* tree_lookup_time_ms){
    // Find the avg distance from each point in new_map to k closest points in base_map.
    // Classify as a change if that avg dist is above / below a threshold

    (void) auxiliary_new_map;

    if (tree_build_time_ms) {
        *tree_build_time_ms = 0.0;
    }
    if (tree_lookup_time_ms) {
        *tree_lookup_time_ms = 0.0;
    }

    if (!base_map || !new_map || !diff_map || base_map->empty() || new_map->empty()) {
        return;
    }

    if (k_nearest_pts <= 0) {
        return;
    }

    const auto tree_build_start_time = std::chrono::steady_clock::now();
    pcl::KdTreeFLANN<PointType> base_kdtree;
    base_kdtree.setInputCloud(base_map);
    const auto tree_build_end_time = std::chrono::steady_clock::now();
    if (tree_build_time_ms) {
        *tree_build_time_ms = std::chrono::duration<double, std::milli>(tree_build_end_time - tree_build_start_time).count();
    }

    // Never ask the tree for more neighbors than it holds; the distance vector
    // is only resized to the number of matches actually found
    const int k = std::min(static_cast<int>(k_nearest_pts), static_cast<int>(base_map->size()));

    const auto tree_lookup_start_time = std::chrono::steady_clock::now();
    #pragma omp parallel for num_threads(num_threads_) if(use_parallelization)
    for (int i = 0; i < new_map->size(); i++) {
        std::vector<int> idx;
        std::vector<float> dist;
        PointType search_point;
        PointType diff_point;

        search_point = (*new_map)[i];
        int found = base_kdtree.nearestKSearch(search_point, k, idx, dist);
        if (found <= 0) { continue; }

        float avg_dist_base = 0;

        for(int j=0;j<found;j++){
            avg_dist_base += std::abs(dist[j]);
        }

        avg_dist_base /= found;

        if (avg_dist_base  > dist_thresh_lower && avg_dist_base < dist_thresh_upper) {
            diff_point = search_point;
            
            mtx.lock();
            diff_map->push_back(diff_point);
            mtx.unlock();
        }
    }
    const auto tree_lookup_end_time = std::chrono::steady_clock::now();
    if (tree_lookup_time_ms) {
        *tree_lookup_time_ms = std::chrono::duration<double, std::milli>(tree_lookup_end_time - tree_lookup_start_time).count();
    }
}

void ChangeDetector::filterChanges(ChangeManager& changeManager, rclcpp::Time t2b, int scene_index) {

    auto noise_start_time = std::chrono::steady_clock::now();

    filterOutNoiseMap(this->tempPosDiff, filter_k_nearest_pts, filter_dist_thresh_upper);
    filterOutNoiseMap(this->tempNegDiff, filter_k_nearest_pts, filter_dist_thresh_upper);

    auto noise_end_time = std::chrono::steady_clock::now();
    double noise_time = std::chrono::duration<double, std::milli>(noise_end_time - noise_start_time).count();
    if (change_calls == 1) {
        avg_noise_filter_time = noise_time;
    }
    else {
        avg_noise_filter_time = (avg_noise_filter_time * (change_calls - 1)) + noise_time;
        avg_noise_filter_time /= change_calls;
    }
    if (this->printTiming) {
        std::cout << "Noise Filter Time: " << noise_time << " ms" << std::endl;
        std::cout << "Average Noise Filter Time: " << avg_noise_filter_time << " ms" << std::endl;
    }

    auto cluster_start_time = std::chrono::steady_clock::now();

    // Add change points to change manager
    int num_change_objects = changeManager.get_num_changes();
    changeManager.add_changes(this->tempPosDiff, t2b, scene_index, true);
    changeManager.add_changes(this->tempNegDiff, t2b, scene_index, false);

    auto cluster_end_time = std::chrono::steady_clock::now();
    double cluster_time = std::chrono::duration<double, std::milli>(cluster_end_time - cluster_start_time).count();
    if (change_calls == 1) {
        avg_cluster_filter_time = cluster_time;
    }
    else {
        avg_cluster_filter_time = (avg_cluster_filter_time * (change_calls - 1)) + cluster_time;
        avg_cluster_filter_time /= change_calls;
    }
    if (this->printTiming) {
        std::cout << "Cluster Filter Time: " << cluster_time << " ms" << std::endl;
        std::cout << "Average Cluster Filter Time: " << avg_cluster_filter_time << " ms" << std::endl;
    }

    // For new changes, check Bhattacharyya distance to ground plane
    this->tempPosDiff->clear();
    this->tempNegDiff->clear();
    for (int i=num_change_objects; i<changeManager.get_num_changes(); i++) {
        Change change = changeManager.get_change_list()[i];

        // Change points are in world coordinates but the ground plane estimates were
        // fit in the centered local frame of each submap; compare in that frame
        pcl::PointCloud<PointType> local_points;
        Eigen::Affine3f to_local = Eigen::Affine3f::Identity();

        bool bhat;
        if (change.is_positive) {
            // If positive, non-ground points were in new but not base map, check against base map ground plane
            to_local.translation() = -this->base_ground_center_;
            pcl::transformPointCloud(*change.points, local_points, to_local);
            bhat = this->g_base.BhatFilter(local_points);
        }
        else {
            to_local.translation() = -this->new_ground_center_;
            pcl::transformPointCloud(*change.points, local_points, to_local);
            bhat = this->g_new.BhatFilter(local_points);
        }

        if (bhat) {
            changeManager.delete_change(i);
            i--;
        }
        else {
            // Add correct change to intra map
            if (change.is_positive) {
                *(this->tempPosDiff) += *change.points;
            }
            else {
                *(this->tempNegDiff) += *change.points;
            }
        }
    }

    // Get changes that passed filters and add to intra map
    *(this->intraMapPosDiff) += *this->tempPosDiff;
    *(this->intraMapNegDiff) += *this->tempNegDiff;
}

void ChangeDetector::convertToFOV(pcl::PointCloud<PointType>::Ptr map, std::pair<Eigen::Vector3f, Eigen::Quaternionf> pose, double angle_range_start, double angle_range_end ){
    // Converts map to range image then back to pointcloud based on that range image.
    // Should do nothing if map is the scan associated with pose, and all other things nominal
    
    std::vector<std::vector<double>> rangeImg;
    std::vector<std::vector<int>> rangeImgIdxs;

    getRangeMap(map, pose.first, pose.second, rangeImg, rangeImgIdxs, angle_range_start, angle_range_end);

    pcl::PointCloud<PointType>::Ptr map_copy(std::make_shared<pcl::PointCloud<PointType>>());

    for (int i = 0; i < rangeImgIdxs.size();i++){
        for(int j=0;j<rangeImgIdxs[i].size();j++){
            if(rangeImgIdxs[i][j]!=-1){
                map_copy->push_back((*map)[rangeImgIdxs[i][j]]);
            }
        }
    }

    *map = *map_copy;
}

void ChangeDetector::checkSensorFOVDiffMaps(SubmapType baseMapKeyframes, pcl::PointCloud<PointType>::Ptr diff_map, double angle_range_start, double angle_range_end ){
    // For each scan in baseMapKeyframes, compare the range image of that scan with the range image generated by 
    // the diff map projected at that scan's position. If the range value for a diff map point is much further than
    // the range value of the baseMapKeyframes point, we can infer that the baseMapKeyframes point blocked vision of 
    // the change and therefore do not trust it as a diff point. 

    std::unordered_set<int> idxs;

    std::vector<pcl::PointCloud<PointType>::Ptr> keyframes = baseMapKeyframes.first;
    std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> keyframePoses = baseMapKeyframes.second;

    #pragma omp parallel for num_threads(num_threads_) 
    for(int i=0;i<keyframes.size();i++){
        std::vector<std::vector<double>> baseRangeImg;
        std::vector<std::vector<int>> baseRangeImgIdxs;

        std::vector<std::vector<double>> diffRangeImg;
        std::vector<std::vector<int>> diffRangeImgIdxs;

        getRangeMap(keyframes[i], keyframePoses[i].first, keyframePoses[i].second, baseRangeImg, baseRangeImgIdxs, angle_range_start, angle_range_end);
        getRangeMap(diff_map, keyframePoses[i].first, keyframePoses[i].second, diffRangeImg, diffRangeImgIdxs, angle_range_start, angle_range_end);

        for(int j=0;j<baseRangeImg.size();j++){
            for(int k=0;k<baseRangeImg[j].size();k++){
                float dist = diffRangeImg[j][k] - baseRangeImg[j][k];
                if(diffRangeImgIdxs[j][k] != -1 && baseRangeImgIdxs[j][k] != -1 && dist < thr_range_img_diff){ // Important, note it's not distance but diff - base
                    
                    mtx.lock();
                    // std::cout<<k*range_img_theta_step<<std::endl;
                    idxs.insert(diffRangeImgIdxs[j][k]);
                    mtx.unlock();
                    
                }
            }
        }
    }

    pcl::PointCloud<PointType>::Ptr diff_map_copy(std::make_shared<pcl::PointCloud<PointType>>());

    std::unordered_set<int>::iterator itr;
    for (itr = idxs.begin(); itr != idxs.end();itr++){
        diff_map_copy->push_back((*diff_map)[*itr]);
    }

    *diff_map = *diff_map_copy;
}

void ChangeDetector::getRangeMap(pcl::PointCloud<PointType>::Ptr cloud, Eigen::Vector3f trans_pose, Eigen::Quaternionf trans_quat, std::vector<std::vector<double>>& rangeImg, std::vector<std::vector<int>>& rangeImgIdxs, double angle_range_start, double angle_range_end ){
    // Creates a range image using cloud from the position of trans_pose

    int imgHeight = ceil((2*sensor_fov_angle) / range_img_phi_step);
    int imgWidth = ceil(360.0/range_img_theta_step);
    
    rangeImg = std::vector<std::vector<double>>(imgHeight,  std::vector<double>(imgWidth, sensor_fov_range));
    rangeImgIdxs = std::vector<std::vector<int>>(imgHeight,  std::vector<int>(imgWidth, -1));

    Eigen::Matrix4f keyframe_transform = Eigen::Matrix4f::Identity();
    keyframe_transform.block<3, 3>(0, 0) = trans_quat.toRotationMatrix();
    keyframe_transform.block<3, 1>(0, 3) = trans_pose;
    const Eigen::Matrix4f world_to_local = keyframe_transform.inverse();

    for(int idx=0;idx<cloud->size();idx++){
        PointType pt = (*cloud)[idx];
        Eigen::Vector4f pose;
        pose << pt.x, pt.y, pt.z, 1.0;
        Eigen::Vector4f transformedPose = world_to_local * pose; // point in local coordinates
        Eigen::Vector3f transformed_vector = transformedPose.head<3>(); 

        if(transformed_vector.norm()>sensor_fov_range){
            continue;
        }

        float p = Eigen::Vector2f(transformed_vector[0], transformed_vector[1]).norm();
        float depth = transformed_vector.norm();
        float theta = (atan2f(transformed_vector[1], transformed_vector[0]) + M_PI) *  (180.0/M_PI);
        float phi = atan2f(transformed_vector[2], p) * (180.0/M_PI);

        if(abs(phi)>sensor_fov_angle){
            continue;
        }

        //if its not in the theta range
        if (!((angle_range_start <= angle_range_end && theta >= angle_range_start && theta <= angle_range_end) || (angle_range_start > angle_range_end && (theta >= angle_range_start|| theta <= angle_range_end)))) {
            continue;
        }
       
        int i = floor((phi + sensor_fov_angle)/(range_img_phi_step));
        int j = floor(theta / range_img_theta_step);

        // std::cout<<"Height and Width: "<<imgHeight<<" "<<imgWidth<<std::endl;
        // std::cout<<i<<" "<<j<<" "<<phi<<" "<<theta<<std::endl;
        if(i<0||i>=imgHeight||j<0||j>=imgWidth){
            // std::cout<<"Out of Bounds: "<<p << " " << theta << " " << phi << std::endl;
        }else{
            if(rangeImg[i][j]>depth){
                // mtx.lock();
                rangeImg[i][j] = depth;
                rangeImgIdxs[i][j] = idx;
                // mtx.unlock();
            }
            else{
                // std::cout<<"Excluded from range img"<<std::endl;
            }
        }
    }
}

void ChangeDetector::filterOutNoiseMap(pcl::PointCloud<PointType>::Ptr map, int filter_k_nearest_pts, double filter_dist_thresh_upper){
    // Remove all points from map that do not have a group of close points

    if (map->points.size() == 0) { return; }

    pcl::PointCloud<PointType>::Ptr map_copy(std::make_shared<pcl::PointCloud<PointType>>());

    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(map);

    const int k = std::min(filter_k_nearest_pts, static_cast<int>(map->size()));

    #pragma omp parallel for num_threads(num_threads_)
    for (int i = 0; i < map->size(); i++) {

        std::vector<int> idx;
        std::vector<float> dist;
        PointType search_point;
        PointType diff_point;
        search_point = (*map)[i];
        int found = kdtree.nearestKSearch(search_point, k, idx, dist);
        if (found <= 0) { continue; }

        float avg_dist = 0;

        for(int j=0;j<found;j++){
            avg_dist += std::abs(dist[j]);
        }

        avg_dist /= found;

        if (avg_dist<filter_dist_thresh_upper) {
            diff_point = search_point;

            mtx.lock();
            map_copy->push_back(diff_point);
            mtx.unlock();
        }
    }

    *map = *map_copy;
}
