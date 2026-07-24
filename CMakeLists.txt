###########################################################
#                                                         #
# Copyright (c)                                           #
#                                                         #
# The Verifiable & Control-Theoretic Robotics (VECTR) Lab #
# University of California, Los Angeles                   #
#                                                         #
# Authors: David Thorne, Brett T. Lopez                   #
# Contact: {davidthorne, btlopez}@ucla.edu                #
#                                                         #
###########################################################

cmake_minimum_required(VERSION 3.12.4)
project(change_detection)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE "Release")

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ChangeCluster.msg"
  "msg/ChangeList.msg"
  "msg/Descriptor.msg"
  "msg/OptmapPose.msg"
  "srv/OptmapHull.srv"
  "srv/PublishChangesBetweenTimes.srv"
  "srv/PublishSceneAtTime.srv"
  DEPENDENCIES builtin_interfaces std_msgs sensor_msgs geometry_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

include(FindOpenMP)
if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
else(OPENMP_FOUND)
  message("ERROR: OpenMP could not be found.")
endif(OPENMP_FOUND)

include_directories(
  include
  SYSTEM
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${rclcpp_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${std_srvs_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${geometry_msgs_INCLUDE_DIRS}
  ${visualization_msgs_INCLUDE_DIRS}
  ${rcl_interfaces_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
  ${pcl_ros_INCLUDE_DIRS}
)

add_library(ground_removal STATIC src/ground_seg/GroundRemoval.cc)
target_link_libraries(ground_removal ${PCL_LIBRARIES} ${OpenMP_LIBS} "${cpp_typesupport_target}")

add_library(change_detector STATIC src/change_detect/change_detector.cc)
target_link_libraries(change_detector ${PCL_LIBRARIES} ${OpenMP_LIBS} ground_removal change_manager "${cpp_typesupport_target}")

add_library(change_manager STATIC src/change_manager/change_manager.cc)
target_link_libraries(change_manager ${PCL_LIBRARIES} ${OpenMP_LIBS} "${cpp_typesupport_target}")

ament_target_dependencies(change_detector rclcpp)

# Change Detection
add_executable(change_detector_node src/util/SortedFeatureList.cc src/change_detect/change_detection_node.cc)
target_compile_options(change_detector_node PRIVATE ${OpenMP_FLAGS})
target_link_libraries(change_detector_node ${PCL_LIBRARIES} ${OpenMP_LIBS} Threads::Threads change_detector "${cpp_typesupport_target}")
ament_target_dependencies(change_detector_node
  "pcl_ros"
  "rclcpp"
  "pcl_conversions"
  "sensor_msgs"
  "geometry_msgs"
  "visualization_msgs"
  "std_msgs"
  "std_srvs"
  "builtin_interfaces"
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  rosidl_default_runtime
  rclcpp 
  std_msgs 
  std_srvs
  builtin_interfaces
  sensor_msgs 
  geometry_msgs 
  visualization_msgs
  pcl_ros)
ament_package()

# Binaries
install( TARGETS change_detector_node
         DESTINATION lib/${PROJECT_NAME} )
install( DIRECTORY cfg launch
         DESTINATION share/${PROJECT_NAME} )

link_directories(${PCL_LIBRARY_DIRS})
