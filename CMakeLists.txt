cmake_minimum_required(VERSION 3.0.2)
project(scannet_sens_rosbag)

add_compile_options(-Wall -Wextra -Wpedantic)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosbag
  sensor_msgs
  geometry_msgs
  tf2_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/../../data/SCANNET/ScanNet/SensReader/c++/src
)

add_executable(scannet_sens_to_rosbag src/scannet_sens_to_rosbag.cpp)
add_dependencies(scannet_sens_to_rosbag ${catkin_EXPORTED_TARGETS})
target_link_libraries(scannet_sens_to_rosbag
  ${catkin_LIBRARIES}
)
