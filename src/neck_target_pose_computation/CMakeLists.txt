cmake_minimum_required(VERSION 2.8.3)
project(neck_target_pose_computation)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  pcl_conversions
  tf2_ros
  lwr_controllers
)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED COMPONENTS common kdtree search filters)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs pcl_conversions tf2_ros lwr_controllers
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(neck_target_pose_computation_node src/neck_target_pose_computation_node.cpp)

add_dependencies(neck_target_pose_computation_node ${catkin_EXPORTED_TARGETS})

target_link_libraries(neck_target_pose_computation_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

add_executable(probe_tip_tf_broadcaster src/probe_tip_tf_broadcaster.cpp)

add_dependencies(probe_tip_tf_broadcaster ${catkin_EXPORTED_TARGETS})

target_link_libraries(probe_tip_tf_broadcaster
  ${catkin_LIBRARIES}
)
