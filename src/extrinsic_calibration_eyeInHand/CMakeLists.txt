cmake_minimum_required(VERSION 2.8.3)
project(extrinsic_calibration_eyeInHand)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  geometry_msgs
  tf2_ros
  cv_bridge
)

catkin_python_setup()

catkin_package()

catkin_install_python(PROGRAMS
  scripts/pose_to_tf_node.py
  scripts/check_ee_tooltip_consistency.py
  scripts/inspect_pose_topic.py
  scripts/checkerboard_detector_node.py
  scripts/sample_recorder_node.py
  scripts/holdout_validation_node.py
  scripts/compare_calibrations.py
  scripts/finalize_calibration.py
  scripts/static_calibration_publisher_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
