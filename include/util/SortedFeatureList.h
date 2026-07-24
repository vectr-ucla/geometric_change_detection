#pragma once

#include "util/util.h"

// Lightweight variant of the features & sorted feature list used in OptMap
class Feature {
    public:
        typedef Eigen::Vector3f Position;
        typedef Eigen::VectorXf Descriptor;

        Feature(int scan_index) : m_scan_index(scan_index), m_init_flags(Feature::EMPTY) {}

        inline int get_scan_index() const { return m_scan_index; }
        inline rclcpp::Time get_timestamp() const { return m_timestamp; }
        inline const Position& get_position() const { return m_position; }
        inline const Descriptor& get_descriptor() const { return m_descriptor; }
        inline const unsigned int get_init_flags() const { return m_init_flags; }

        inline bool is_fully_init() const { return m_init_flags == FULLY_INIT; }

        inline void set_timestamp(rclcpp::Time time) { m_timestamp = time; m_init_flags |= TIME_INIT; }
        inline void set_position(const Position& position) { m_position = position; m_init_flags |= POS_INIT; }
        inline void set_descriptor(const Descriptor& desc) { m_descriptor = desc; m_init_flags |= DESCRIPTOR_INIT; }

        enum INIT_FLAGS
        {
            EMPTY = 0,
            TIME_INIT = (1u << 0),
            POS_INIT = (1u << 1),
            DESCRIPTOR_INIT = (1u << 2),
            FULLY_INIT = (TIME_INIT | POS_INIT | DESCRIPTOR_INIT)
        };
    
    private:
        int m_scan_index;

        rclcpp::Time m_timestamp;
        Position m_position;
        Descriptor m_descriptor;

        // bitmask of `INIT_FLAGS` for which fields have been initialized
        unsigned int m_init_flags;
};

class SortedFeatureList {
    public:
        SortedFeatureList();
        ~SortedFeatureList();

        void update_unique_scan_dist(float usd) { this->unique_scan_dist = usd; }

        // accessing the feature returned by this method requires acquiring the lock on `features_mutex`
        inline Feature& at(int feature_index) {
            assert(feature_index < get_num_features());
            return contents[feature_index];
        }

        // returns the number of fully-initialized (meaning all fields are set) features
        inline int get_num_features() const {
            return prev_feature_index + 1;
        }

        // calling this function requires acquiring the lock on `distances_mutex`
        inline float get_distance_between_descriptors(int feature_index1, int feature_index2) const {
            assert(feature_index1 < get_num_features() && feature_index2 < get_num_features());
            return descriptor_distances[feature_index1][feature_index2];
        };

        // these two functions allow for accessing features that are not fully initialized
        Feature& at_all_features(int feature_index) {
            return contents[feature_index];
        }

        int get_num_features_all_features() const {
            return contents.size();
        }

        // the number of descriptors that don't have an entry in the distance matrix
        int get_distances_queue_size();

        // clear all data
        void clear();

        /*
        If `scan_index` is greater than the scan index of the last fully-initialized feature, then the 
        feature with the corresponding scan index is (1) first created if it doesn't exist, then (2)
        updated by calling `modify_feature_func` on it.

        Otherwise, nothing happens. We do this to account for dropped and out-of-order data messages.
        
        In the case the feature becomes fully-initialized, and is outside the given distance threshold
        (see cfg/optmap.yaml) from its neighboring features, the feature is marked as such and preceeding
        features that are not so are deleted from memory.

        @param
            `scan_index`: scan index of the feature to be updated / added if it doesn't exist
        @param
            `modify_feature_func`: function to modify the feature
        */
        bool append_feature_data(int scan_index, const std::function<void(Feature &)> &modify_feature_func);
        
        // accessing the `contents` field requires acquiring this lock
        std::mutex features_mutex;

        // calling `get_distance_between_descriptors` requires acquiring this lock
        std::mutex distances_mutex;

    private:
        // Runs on a separate thread. Computes distances between feature locations
        void compute_descriptor_distances();

        // stores the features sorted in ascending order by scan index
        std::vector<Feature> contents;

        // distance matrix for feature descriptors. indexed by a feature's
        // corresponding index in `contents`, not by `scan_index`.
        std::vector<std::vector<float>> descriptor_distances;
        int prev_feature_index;
        float dist_prev_included_element;

        // Worker thread, queue, and synchronization primitives
        std::thread descriptor_distances_thread;
        std::queue<int> descriptor_distances_queue;
        std::mutex descriptor_distances_queue_mutex;
        std::condition_variable descriptor_distances_queue_cv;
        bool descriptor_distances_thread_active;

        // config parameter. Distance requirement between consecutive features
        float unique_scan_dist;
};