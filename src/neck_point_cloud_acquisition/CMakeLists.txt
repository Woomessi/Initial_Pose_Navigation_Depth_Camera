cmake_minimum_required(VERSION 2.8.3)
project(neck_point_cloud_acquisition)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  lwr_controllers
  pcl_conversions
)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(realsense2 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)
find_package(PCL 1.7 REQUIRED COMPONENTS common io filters)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs lwr_controllers pcl_conversions
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${YAML_CPP_INCLUDE_DIR}
  ${realsense2_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(neck_point_cloud_acquisition_node src/neck_point_cloud_acquisition_node.cpp)

add_dependencies(neck_point_cloud_acquisition_node ${catkin_EXPORTED_TARGETS})

target_link_libraries(neck_point_cloud_acquisition_node
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
  ${Boost_LIBRARIES}
  ${PCL_LIBRARIES}
  realsense2::realsense2
)
