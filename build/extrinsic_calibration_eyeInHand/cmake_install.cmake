# Install script for directory: /home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/wu/Documents/project/ROS/initial_location_ws/install")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  include("/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/safe_execute_install.cmake")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/pkgconfig" TYPE FILE FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/extrinsic_calibration_eyeInHand.pc")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/extrinsic_calibration_eyeInHand/cmake" TYPE FILE FILES
    "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/extrinsic_calibration_eyeInHandConfig.cmake"
    "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/extrinsic_calibration_eyeInHandConfig-version.cmake"
    )
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/extrinsic_calibration_eyeInHand" TYPE FILE FILES "/home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/package.xml")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/pose_to_tf_node.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/check_ee_tooltip_consistency.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/inspect_pose_topic.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/checkerboard_detector_node.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/sample_recorder_node.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/holdout_validation_node.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/compare_calibrations.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/finalize_calibration.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/extrinsic_calibration_eyeInHand" TYPE PROGRAM FILES "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeInHand/catkin_generated/installspace/static_calibration_publisher_node.py")
endif()

if(NOT CMAKE_INSTALL_COMPONENT OR "${CMAKE_INSTALL_COMPONENT}" STREQUAL "Unspecified")
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/extrinsic_calibration_eyeInHand" TYPE DIRECTORY FILES
    "/home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/config"
    "/home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/launch"
    "/home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/rviz"
    )
endif()

