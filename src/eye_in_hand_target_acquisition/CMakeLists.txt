cmake_minimum_required(VERSION 2.8.3)
project(eye_in_hand_target_acquisition)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_srvs
  geometry_msgs
  lwr_controllers
)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(realsense2 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)

catkin_package(
  CATKIN_DEPENDS roscpp std_srvs geometry_msgs lwr_controllers
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${YAML_CPP_INCLUDE_DIR}
  ${realsense2_INCLUDE_DIR}
  ${Boost_INCLUDE_DIRS}
)

add_executable(eye_in_hand_target_node src/eye_in_hand_target_node.cpp)

add_dependencies(eye_in_hand_target_node ${catkin_EXPORTED_TARGETS})

target_link_libraries(eye_in_hand_target_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  ${YAML_CPP_LIBRARIES}
  ${Boost_LIBRARIES}
  realsense2::realsense2
)
