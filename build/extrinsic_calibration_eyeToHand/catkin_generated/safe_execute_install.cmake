execute_process(COMMAND "/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeToHand/catkin_generated/python_distutils_install.sh" RESULT_VARIABLE res)

if(NOT res EQUAL 0)
  message(FATAL_ERROR "execute_process(/home/wu/Documents/project/ROS/initial_location_ws/build/extrinsic_calibration_eyeToHand/catkin_generated/python_distutils_install.sh) returned error code ")
endif()
