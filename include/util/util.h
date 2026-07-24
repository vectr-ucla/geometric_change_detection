/*********************************************************************
 *                                                                   *
 * Copyright (c)                                                     *
 *                                                                   *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab           *
 * University of California, Los Angeles                             *
 *                                                                   *
 * Authors: David Thorne, Nakul Joshi, Aiden Wong, & Brett T. Lopez  *
 * Contact: {davidthorne, nakuljoshi, aidenwong, btlopez}@ucla.edu   *
 *                                                                   *
 *********************************************************************/

// SYSTEM

#pragma once  
#include <atomic>

#ifdef HAS_CPUID
#include <cpuid.h>
#endif

#include <sstream>
#include <queue>
#include <Eigen/Eigenvalues>

template <typename T>
std::string to_string_with_precision(const T a_value, const int n = 6) {
  std::ostringstream out;
  out.precision(n);
  out << std::fixed << a_value;
  return out.str();
}

// ROS
#include "rclcpp/rclcpp.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// BOOST - Geometry
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

// PCL
#define PCL_NO_PRECOMPILE
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/kdtree/kdtree_flann.h>

// CUSTOM MESSAGES
#include "change_detection/msg/descriptor.hpp"
#include "change_detection/msg/optmap_pose.hpp"
#include <change_detection/srv/optmap_hull.hpp>

// TODO: Change PointType to pcl::PointXYZ for simplicity and readability
struct EIGEN_ALIGN16 Point {
  Point() : data{0.f, 0.f, 0.f, 1.f} {}

  PCL_ADD_POINT4D;
  float intensity; // intensity
  union {
    std::uint32_t t;  // time since beginning of scan in nanoseconds
    float time;       // time since beginning of scan in seconds
    double timestamp; // absolute timestamp in seconds
  };
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
 
POINT_CLOUD_REGISTER_POINT_STRUCT(
    Point,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
        std::uint32_t, t, t)(float, time, time)(double, timestamp, timestamp))

typedef Point PointType;

// #endif
