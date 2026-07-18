# Source (do not execute) this file to get both this package's workspace
# and the KUKA LWR driver's workspace (kuka_ws, which builds
# lwr_controllers -- the package/message that /cartesian_position/pose/*
# actually publishes as) on ROS_PACKAGE_PATH/PYTHONPATH in the same shell.
#
# Usage:
#   source /home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/env.sh
#
# Why this exists: kuka_ws and initial_location_ws are independent catkin
# workspaces (neither is built with --extend against the other). Each
# workspace's own devel/setup.bash recomputes ROS_PACKAGE_PATH/PYTHONPATH
# from its own recorded build-time chain and *overwrites* the shell's
# existing values rather than appending to them, so sourcing both
# setup.bash files back-to-back silently drops whichever was sourced
# first. Prepending the second workspace's paths by hand (below) avoids
# that.
#
# If kuka_ws moves, gets renamed, or the robot driver moves to a
# different workspace, update KUKA_WS below to match.

KUKA_WS=/home/wu/Documents/project/ROS/kuka_ws
THIS_WS=/home/wu/Documents/project/ROS/initial_location_ws

source /opt/ros/kinetic/setup.bash
source "$THIS_WS/devel/setup.bash"
export ROS_PACKAGE_PATH="$KUKA_WS/src:$ROS_PACKAGE_PATH"
export PYTHONPATH="$KUKA_WS/devel/lib/python2.7/dist-packages:$PYTHONPATH"

unset KUKA_WS THIS_WS
