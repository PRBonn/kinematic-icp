cmake_minimum_required(VERSION 3.16)
project(check_timestamps CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_BUILD_TYPE Release)
find_package(ament_cmake REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)

# The source file of the authors is compiled as it is
add_executable(check_timestamps check_timestamps.cpp
                                ${KINEMATIC_ICP_ROS_DIR}/src/kinematic_icp_ros/utils/TimeStampHandler.cpp)
target_include_directories(check_timestamps PRIVATE ${KINEMATIC_ICP_ROS_DIR}/include)
ament_target_dependencies(check_timestamps laser_geometry rclcpp rosbag2_cpp sensor_msgs tf2)
