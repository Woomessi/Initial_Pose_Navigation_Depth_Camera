/*
 * probe_tip_tf_broadcaster.cpp
 *
 * Publishes a single static TF transform representing where Module 2
 * currently assumes the ultrasound probe TCP is, purely from the same
 * `probe_tool_length_m` parameter neck_target_pose_computation_node uses
 * for E_T_P (identity rotation, translation along the flange's local +Z
 * axis) -- NOT from the URDF's separate tool/tool_ee/tcp chain, which is
 * unrelated and only cosmetic (see README).
 *
 * Because this is attached to the real flange link (flange_link_id,
 * default "lwr_7_link") with a static (fixed) offset, it moves live with
 * the robot in RViz/TF: as the arm moves, this frame moves with it,
 * continuously showing the assumed current probe-tip location -- distinct
 * from /target_probe_pose_candidate, which only appears once, as the
 * *target* pose after a completed three-point selection.
 */

#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "probe_tip_tf_broadcaster");
    ros::NodeHandle pnh("~");

    double probe_tool_length_m = 0.0;
    std::string flange_link_id, probe_tip_frame_id;
    pnh.param("probe_tool_length_m", probe_tool_length_m, probe_tool_length_m);
    pnh.param<std::string>("flange_link_id", flange_link_id, "lwr_7_link");
    pnh.param<std::string>("probe_tip_frame_id", probe_tip_frame_id, "probe_tip");

    geometry_msgs::TransformStamped tf_msg;
    tf_msg.header.stamp = ros::Time::now();
    tf_msg.header.frame_id = flange_link_id;
    tf_msg.child_frame_id = probe_tip_frame_id;
    tf_msg.transform.translation.x = 0.0;
    tf_msg.transform.translation.y = 0.0;
    tf_msg.transform.translation.z = probe_tool_length_m;
    tf_msg.transform.rotation.x = 0.0;
    tf_msg.transform.rotation.y = 0.0;
    tf_msg.transform.rotation.z = 0.0;
    tf_msg.transform.rotation.w = 1.0;

    static tf2_ros::StaticTransformBroadcaster broadcaster;
    broadcaster.sendTransform(tf_msg);

    ROS_INFO("[probe_tip_tf_broadcaster] Publishing static TF '%s' -> '%s': "
             "translation=[0, 0, %.6f] m, identity rotation (probe_tool_length_m=%.6f).",
             flange_link_id.c_str(), probe_tip_frame_id.c_str(), probe_tool_length_m,
             probe_tool_length_m);

    ros::spin();
    return 0;
}
