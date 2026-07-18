/*
 * neck_target_pose_computation_node.cpp
 *
 * Module 2: three-point interaction and target pose computation.
 *
 * Consumes the frozen neck point cloud and frozen camera pose published by
 * Module 1, plus three ordered /clicked_point selections (target, head-side,
 * foot-side). Snaps each click to the frozen surface, fits a local plane
 * with PCA, orients the outward normal toward the frozen camera origin,
 * projects the head-to-foot direction into the local tangent plane,
 * constructs a right-handed ultrasound probe coordinate system, applies a
 * safe pre-contact offset, and converts the result into a candidate robot
 * flange pose using the fixed tool transform E_T_P: a pure translation of
 * `probe_tool_length_m` along the flange's local +Z axis with identity
 * rotation (confirmed correct in form; the length itself is an
 * operator-supplied parameter, since it depends on whichever probe and
 * connector is currently mounted).
 *
 * This node performs NO RViz-click *interpretation beyond click order* and
 * NO live RealSense acquisition. Once a candidate flange pose passes all
 * geometric validation, it is converted from geometry_msgs/PoseStamped into
 * lwr_controllers/PoseRPY using the ZYX convention (matching
 * ultrasound_traj_cartesian_node.cpp's own R_target construction) and held
 * pending explicit operator confirmation on /neck_target_pose/confirm
 * (std_msgs/Empty). On confirmation it is published exactly once to
 * /ee_cartesian_target for that node to execute; this is a lightweight,
 * single-step gate (no separate ARM step, no re-validation node).
 *
 * Topic in  : /neck_point_cloud_frozen      (sensor_msgs/PointCloud2)
 * Topic in  : /realsense_pose_in_base       (geometry_msgs/PoseStamped)
 * Topic in  : /clicked_point                (geometry_msgs/PointStamped)
 * Topic in  : /neck_target_selection/reset  (std_msgs/Empty)
 * Topic in  : /neck_target_selection/undo   (std_msgs/Empty)
 * Topic in  : /neck_target_pose/confirm     (std_msgs/Empty)
 * Topic in  : /cartesian_position/pose/end_effector (lwr_controllers/PoseRPY)
 * Topic out : /selected_target_point, /selected_head_point,
 *             /selected_foot_point, /corrected_target_surface_point
 *             (geometry_msgs/PointStamped)
 * Topic out : /local_surface_normal, /head_foot_direction,
 *             /probe_long_axis_direction (geometry_msgs/Vector3Stamped)
 * Topic out : /target_probe_pose_candidate, /target_end_effector_pose_candidate
 *             (geometry_msgs/PoseStamped)
 * Topic out : /target_local_surface_patch (sensor_msgs/PointCloud2, optional)
 * Topic out : /neck_target_pose/state, /neck_target_pose/result (std_msgs/String)
 * Topic out : /ee_cartesian_target (lwr_controllers/PoseRPY, NOT latched)
 */

#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <lwr_controllers/PoseRPY.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/centroid.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/filter.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr double kTimestampToleranceSec = 0.001;  // 1 ms; Module 1 stamps the
// frozen cloud and the frozen camera pose with the exact same ros::Time, so
// this only needs to absorb floating-point/serialization noise, not clock
// drift between two independent publications.

bool vec3Finite(const Eigen::Vector3d& v) {
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

bool rotationValid(const Eigen::Matrix3d& R, double orth_tol, double det_tol,
                    std::string& reason) {
    if (!R.allFinite()) {
        reason = "rotation matrix contains non-finite values";
        return false;
    }
    Eigen::Matrix3d should_be_I = R.transpose() * R - Eigen::Matrix3d::Identity();
    double orth_err = should_be_I.norm();
    double det = R.determinant();
    if (orth_err > orth_tol) {
        reason = "rotation matrix is not orthogonal (err=" + std::to_string(orth_err) + ")";
        return false;
    }
    if (std::abs(det - 1.0) > det_tol) {
        reason = "rotation determinant is not +1 (det=" + std::to_string(det) + ")";
        return false;
    }
    return true;
}

geometry_msgs::PointStamped toPointStamped(const Eigen::Vector3d& p, const std::string& frame_id,
                                           const ros::Time& stamp) {
    geometry_msgs::PointStamped msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    msg.point.x = p.x();
    msg.point.y = p.y();
    msg.point.z = p.z();
    return msg;
}

geometry_msgs::Vector3Stamped toVector3Stamped(const Eigen::Vector3d& v,
                                               const std::string& frame_id,
                                               const ros::Time& stamp) {
    geometry_msgs::Vector3Stamped msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    msg.vector.x = v.x();
    msg.vector.y = v.y();
    msg.vector.z = v.z();
    return msg;
}

geometry_msgs::PoseStamped toPoseStamped(const Eigen::Isometry3d& T, const std::string& frame_id,
                                         const ros::Time& stamp) {
    geometry_msgs::PoseStamped msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    Eigen::Vector3d t = T.translation();
    Eigen::Quaterniond q(T.rotation());
    q.normalize();
    msg.pose.position.x = t.x();
    msg.pose.position.y = t.y();
    msg.pose.position.z = t.z();
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    return msg;
}

// R = Rz(yaw) * Ry(pitch) * Rx(roll) -- same composition order as
// ultrasound_traj_cartesian_node.cpp's R_target build and KDL::Rotation::RPY().
Eigen::Matrix3d rpyToRotation(double roll, double pitch, double yaw) {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

// Principal-branch ZYX extraction -- byte-for-byte the same atan2 formulas
// used in ultrasound_traj_cartesian_node.cpp (lines 116-119) to convert an
// outgoing /ee_cartesian_target into the roll/pitch/yaw it will actually
// execute against.
void extractZYXPrincipal(const Eigen::Matrix3d& R, double& roll, double& pitch, double& yaw) {
    yaw = std::atan2(R(1, 0), R(0, 0));
    pitch = std::atan2(-R(2, 0), std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2)));
    roll = std::atan2(R(2, 1), R(2, 2));
}

// Supplementary ZYX solution: (roll+pi, pi-pitch, yaw+pi) mod 2*pi, obtained
// by taking the other sign of the sqrt(...) term inside atan2. Represents
// the exact same rotation as the principal branch away from the singularity
// at pitch = +-pi/2.
void extractZYXAlternate(const Eigen::Matrix3d& R, double& roll, double& pitch, double& yaw) {
    yaw = std::atan2(-R(1, 0), -R(0, 0));
    pitch = std::atan2(-R(2, 0), -std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2)));
    roll = std::atan2(-R(2, 1), -R(2, 2));
}

double wrapPi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

double angleCloseness(double r1, double p1, double y1, double r2, double p2, double y2) {
    return std::abs(wrapPi(r1 - r2)) + std::abs(wrapPi(p1 - p2)) + std::abs(wrapPi(y1 - y2));
}

}  // namespace

// ─────────────────────────────────────────────────────────────────────────
class NeckTargetPoseComputationNode {
public:
    enum class State {
        WAITING_FOR_FROZEN_DATA,
        WAIT_TARGET,
        WAIT_HEAD,
        WAIT_FOOT,
        COMPUTING,
        POSE_READY,
        TARGET_SENT,
        INVALID_SELECTION,
        ERROR_STATE
    };

    NeckTargetPoseComputationNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh), pnh_(pnh) {
        loadParams();

        pub_state_ = nh_.advertise<std_msgs::String>(state_topic_, 1, true);
        pub_result_ = nh_.advertise<std_msgs::String>(result_topic_, 1, true);
        pub_target_point_ = nh_.advertise<geometry_msgs::PointStamped>(selected_target_topic_, 1, true);
        pub_head_point_ = nh_.advertise<geometry_msgs::PointStamped>(selected_head_topic_, 1, true);
        pub_foot_point_ = nh_.advertise<geometry_msgs::PointStamped>(selected_foot_topic_, 1, true);
        pub_corrected_point_ =
            nh_.advertise<geometry_msgs::PointStamped>(corrected_point_topic_, 1, true);
        pub_normal_ = nh_.advertise<geometry_msgs::Vector3Stamped>(normal_topic_, 1, true);
        pub_head_foot_dir_ =
            nh_.advertise<geometry_msgs::Vector3Stamped>(head_foot_direction_topic_, 1, true);
        pub_long_axis_ =
            nh_.advertise<geometry_msgs::Vector3Stamped>(probe_long_axis_topic_, 1, true);
        pub_probe_pose_ =
            nh_.advertise<geometry_msgs::PoseStamped>(probe_pose_topic_, 1, true);
        pub_flange_pose_ =
            nh_.advertise<geometry_msgs::PoseStamped>(flange_pose_topic_, 1, true);
        if (publish_local_patch_) {
            pub_local_patch_ =
                nh_.advertise<sensor_msgs::PointCloud2>(local_patch_topic_, 1, true);
        }
        // Deliberately NOT latched: a late-connecting subscriber on
        // /ee_cartesian_target must never receive an old motion command
        // just by virtue of reconnecting.
        pub_robot_target_ =
            nh_.advertise<lwr_controllers::PoseRPY>(robot_target_topic_, 1, false);

        // ── Probe axis convention: only the spec's default has been
        //    validated in this session (no physical probe available to
        //    confirm any other mapping) -- refuse to start otherwise rather
        //    than silently applying an unverified axis remap. ─────────────
        if (probe_long_axis_ != "+Y" || probe_beam_axis_ != "+Z") {
            throw std::runtime_error(
                "Unsupported probe axis convention: only the documented default "
                "(probe_long_axis='+Y', probe_beam_axis='+Z') is implemented in this "
                "version. Requested probe_long_axis='" + probe_long_axis_ +
                "', probe_beam_axis='" + probe_beam_axis_ +
                "'. Confirm the real probe TCP convention first (module2.txt section 21), "
                "then extend the implementation deliberately.");
        }

        // ── Probe tool transform: identity rotation, pure translation of
        //    probe_tool_length_m along the flange's local +Z axis. This form
        //    is confirmed correct; only the scalar length is configurable,
        //    since it depends on whichever probe+connector is mounted. ─────
        if (!std::isfinite(probe_tool_length_m_)) {
            throw std::runtime_error("probe_tool_length_m parameter is not finite (got " +
                                      std::to_string(probe_tool_length_m_) + ").");
        }
        E_T_P_ = Eigen::Isometry3d::Identity();
        E_T_P_.translation() = Eigen::Vector3d(0.0, 0.0, probe_tool_length_m_);
        ROS_INFO("[neck_target_pose_computation] Using E_T_P: pure translation [0, 0, %.6f] m "
                 "along the flange's local +Z axis, identity rotation. probe_tool_length_m is "
                 "operator-supplied and depends on the currently mounted probe+connector -- it "
                 "is not independently validated by this node.",
                 probe_tool_length_m_);

        sub_cloud_ = nh_.subscribe(frozen_cloud_topic_, 1,
                                   &NeckTargetPoseComputationNode::cloudCallback, this);
        sub_camera_pose_ = nh_.subscribe(
            frozen_camera_pose_topic_, 1, &NeckTargetPoseComputationNode::cameraPoseCallback, this);
        sub_click_ = nh_.subscribe(clicked_point_topic_, 10,
                                   &NeckTargetPoseComputationNode::clickCallback, this);
        sub_reset_ =
            nh_.subscribe(reset_topic_, 1, &NeckTargetPoseComputationNode::resetCallback, this);
        sub_undo_ =
            nh_.subscribe(undo_topic_, 1, &NeckTargetPoseComputationNode::undoCallback, this);
        sub_current_ee_ = nh_.subscribe(current_end_effector_pose_topic_, 1,
                                        &NeckTargetPoseComputationNode::currentEECallback, this);
        sub_confirm_ = nh_.subscribe(confirm_topic_, 1,
                                     &NeckTargetPoseComputationNode::confirmCallback, this);

        state_ = State::WAITING_FOR_FROZEN_DATA;
        publishState();
        ROS_INFO("[neck_target_pose_computation] State: WAITING_FOR_FROZEN_DATA (waiting for "
                 "'%s' and '%s').",
                 frozen_cloud_topic_.c_str(), frozen_camera_pose_topic_.c_str());
    }

private:
    // ── ROS ──────────────────────────────────────────────────────────────
    ros::NodeHandle& nh_;
    ros::NodeHandle& pnh_;
    ros::Subscriber sub_cloud_, sub_camera_pose_, sub_click_, sub_reset_, sub_undo_;
    ros::Subscriber sub_current_ee_, sub_confirm_;
    ros::Publisher pub_state_, pub_result_;
    ros::Publisher pub_target_point_, pub_head_point_, pub_foot_point_, pub_corrected_point_;
    ros::Publisher pub_normal_, pub_head_foot_dir_, pub_long_axis_;
    ros::Publisher pub_probe_pose_, pub_flange_pose_;
    ros::Publisher pub_local_patch_;
    ros::Publisher pub_robot_target_;

    // ── parameters: 29.1 ─────────────────────────────────────────────────
    std::string base_frame_id_ = "lwr_base_link";
    std::string frozen_cloud_topic_ = "/neck_point_cloud_frozen";
    std::string frozen_camera_pose_topic_ = "/realsense_pose_in_base";
    std::string clicked_point_topic_ = "/clicked_point";

    // ── parameters: 29.2 ─────────────────────────────────────────────────
    // E_T_P is fixed in form (identity rotation, translation purely along
    // the flange's local +Z axis) -- confirmed by the user. Only the scalar
    // length is configurable, since it depends on whichever probe+connector
    // is currently mounted; there is no verified default (see README).
    std::string probe_long_axis_ = "+Y";
    std::string probe_beam_axis_ = "+Z";
    double probe_tool_length_m_ = 0.0;

    // ── parameters: 29.3 ─────────────────────────────────────────────────
    double maximum_snap_distance_ = 0.015;
    double reference_centroid_radius_ = 0.010;
    int minimum_reference_neighbour_count_ = 5;
    double minimum_head_foot_distance_ = 0.12;
    double maximum_head_foot_distance_ = 0.5;

    // ── parameters: 29.4 ─────────────────────────────────────────────────
    double local_surface_radius_ = 0.03;
    int minimum_local_point_count_ = 50;
    double maximum_plane_rms_error_ = 0.003;
    double maximum_target_projection_distance_ = 0.01;
    double minimum_eigenvalue_separation_ = 0.01;

    // ── parameters: 29.5 ─────────────────────────────────────────────────
    double minimum_tangent_projection_norm_ = 0.2;
    double orthogonality_tolerance_ = 0.01;
    double rotation_determinant_tolerance_ = 0.01;

    // ── parameters: 29.6 ─────────────────────────────────────────────────
    double safe_offset_ = 0.30;

    // ── additional parameters (documented in README as extensions beyond
    //    the literal section 29 list) ───────────────────────────────────
    int minimum_cloud_point_count_ = 200;

    // ── PoseStamped -> lwr_controllers/PoseRPY conversion parameters ────
    bool block_publication_near_gimbal_lock_ = true;
    double gimbal_lock_epsilon_ = 1e-3;
    double euler_roundtrip_tolerance_ = 1e-3;

    // ── topics ───────────────────────────────────────────────────────────
    std::string reset_topic_ = "/neck_target_selection/reset";
    std::string undo_topic_ = "/neck_target_selection/undo";
    std::string confirm_topic_ = "/neck_target_pose/confirm";
    std::string state_topic_ = "/neck_target_pose/state";
    std::string result_topic_ = "/neck_target_pose/result";
    std::string selected_target_topic_ = "/selected_target_point";
    std::string selected_head_topic_ = "/selected_head_point";
    std::string selected_foot_topic_ = "/selected_foot_point";
    std::string corrected_point_topic_ = "/corrected_target_surface_point";
    std::string normal_topic_ = "/local_surface_normal";
    std::string head_foot_direction_topic_ = "/head_foot_direction";
    std::string probe_long_axis_topic_ = "/probe_long_axis_direction";
    std::string probe_pose_topic_ = "/target_probe_pose_candidate";
    std::string flange_pose_topic_ = "/target_end_effector_pose_candidate";
    bool publish_local_patch_ = true;
    std::string local_patch_topic_ = "/target_local_surface_patch";
    std::string robot_target_topic_ = "/ee_cartesian_target";
    std::string current_end_effector_pose_topic_ = "/cartesian_position/pose/end_effector";

    // ── tool transform (constructed directly from probe_tool_length_m_,
    //    not loaded from any file) ────────────────────────────────────────
    Eigen::Isometry3d E_T_P_ = Eigen::Isometry3d::Identity();

    // ── frozen-data state ────────────────────────────────────────────────
    sensor_msgs::PointCloud2 last_cloud_msg_;
    bool have_cloud_msg_ = false;
    geometry_msgs::PoseStamped last_camera_msg_;
    bool have_camera_msg_ = false;
    ros::Time accepted_session_stamp_;
    bool frozen_data_ready_ = false;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_{new pcl::PointCloud<pcl::PointXYZ>()};
    pcl::search::KdTree<pcl::PointXYZ>::Ptr kdtree_{new pcl::search::KdTree<pcl::PointXYZ>()};
    Eigen::Vector3d camera_origin_ = Eigen::Vector3d::Zero();

    // ── selection state ──────────────────────────────────────────────────
    State state_ = State::WAITING_FOR_FROZEN_DATA;
    bool have_target_ = false, have_head_ = false, have_foot_ = false;
    Eigen::Vector3d target_snapped_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d head_point_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d foot_point_ = Eigen::Vector3d::Zero();
    double target_snap_dist_ = 0.0, head_snap_dist_ = 0.0, foot_snap_dist_ = 0.0;

    // ── current robot pose (used only to pick the closer ZYX branch when
    //    converting the candidate flange pose; never feeds back into
    //    candidate geometry) ─────────────────────────────────────────────
    lwr_controllers::PoseRPY current_ee_;
    bool have_current_ee_ = false;

    // ── confirmation gate: the converted robot command for the current
    //    POSE_READY candidate, held until an explicit confirm is received ──
    lwr_controllers::PoseRPY pending_robot_target_;
    bool pending_robot_target_valid_ = false;

    // ─────────────────────────────────────────────────────────────────────
    void loadParams() {
        pnh_.param<std::string>("base_frame_id", base_frame_id_, base_frame_id_);
        pnh_.param<std::string>("frozen_cloud_topic", frozen_cloud_topic_, frozen_cloud_topic_);
        pnh_.param<std::string>("frozen_camera_pose_topic", frozen_camera_pose_topic_,
                                 frozen_camera_pose_topic_);
        pnh_.param<std::string>("clicked_point_topic", clicked_point_topic_, clicked_point_topic_);

        pnh_.param<std::string>("probe_long_axis", probe_long_axis_, probe_long_axis_);
        pnh_.param<std::string>("probe_beam_axis", probe_beam_axis_, probe_beam_axis_);
        pnh_.param("probe_tool_length_m", probe_tool_length_m_, probe_tool_length_m_);

        pnh_.param("maximum_snap_distance", maximum_snap_distance_, maximum_snap_distance_);
        pnh_.param("reference_centroid_radius", reference_centroid_radius_,
                   reference_centroid_radius_);
        pnh_.param("minimum_reference_neighbour_count", minimum_reference_neighbour_count_,
                   minimum_reference_neighbour_count_);
        pnh_.param("minimum_head_foot_distance", minimum_head_foot_distance_,
                   minimum_head_foot_distance_);
        pnh_.param("maximum_head_foot_distance", maximum_head_foot_distance_,
                   maximum_head_foot_distance_);

        pnh_.param("local_surface_radius", local_surface_radius_, local_surface_radius_);
        pnh_.param("minimum_local_point_count", minimum_local_point_count_,
                   minimum_local_point_count_);
        pnh_.param("maximum_plane_rms_error", maximum_plane_rms_error_, maximum_plane_rms_error_);
        pnh_.param("maximum_target_projection_distance", maximum_target_projection_distance_,
                   maximum_target_projection_distance_);
        pnh_.param("minimum_eigenvalue_separation", minimum_eigenvalue_separation_,
                   minimum_eigenvalue_separation_);

        pnh_.param("minimum_tangent_projection_norm", minimum_tangent_projection_norm_,
                   minimum_tangent_projection_norm_);
        pnh_.param("orthogonality_tolerance", orthogonality_tolerance_, orthogonality_tolerance_);
        pnh_.param("rotation_determinant_tolerance", rotation_determinant_tolerance_,
                   rotation_determinant_tolerance_);

        pnh_.param("safe_offset", safe_offset_, safe_offset_);
        pnh_.param("minimum_cloud_point_count", minimum_cloud_point_count_,
                   minimum_cloud_point_count_);

        pnh_.param<std::string>("reset_topic", reset_topic_, reset_topic_);
        pnh_.param<std::string>("undo_topic", undo_topic_, undo_topic_);
        pnh_.param<std::string>("confirm_topic", confirm_topic_, confirm_topic_);
        pnh_.param<std::string>("state_topic", state_topic_, state_topic_);
        pnh_.param<std::string>("result_topic", result_topic_, result_topic_);
        pnh_.param("publish_local_patch", publish_local_patch_, publish_local_patch_);
        pnh_.param<std::string>("local_patch_topic", local_patch_topic_, local_patch_topic_);
        pnh_.param<std::string>("robot_target_topic", robot_target_topic_, robot_target_topic_);
        pnh_.param<std::string>("current_end_effector_pose_topic", current_end_effector_pose_topic_,
                                 current_end_effector_pose_topic_);

        pnh_.param("block_publication_near_gimbal_lock", block_publication_near_gimbal_lock_,
                   block_publication_near_gimbal_lock_);
        pnh_.param("gimbal_lock_epsilon", gimbal_lock_epsilon_, gimbal_lock_epsilon_);
        pnh_.param("euler_roundtrip_tolerance", euler_roundtrip_tolerance_,
                   euler_roundtrip_tolerance_);

        ROS_INFO("[neck_target_pose_computation] base_frame_id='%s'", base_frame_id_.c_str());
    }

    // ── frozen point cloud / camera pose reception ──────────────────────
    void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
        last_cloud_msg_ = *msg;
        have_cloud_msg_ = true;
        tryAssociateAndActivate();
    }

    void cameraPoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        last_camera_msg_ = *msg;
        have_camera_msg_ = true;
        tryAssociateAndActivate();
    }

    void tryAssociateAndActivate() {
        if (!have_cloud_msg_ || !have_camera_msg_) return;  // still WAITING, not an error

        if (last_cloud_msg_.header.frame_id != base_frame_id_ ||
            last_camera_msg_.header.frame_id != base_frame_id_) {
            ROS_ERROR("[neck_target_pose_computation] Frozen data frame mismatch: cloud "
                      "frame_id='%s', camera pose frame_id='%s', expected base_frame_id='%s'.",
                      last_cloud_msg_.header.frame_id.c_str(),
                      last_camera_msg_.header.frame_id.c_str(), base_frame_id_.c_str());
            state_ = State::ERROR_STATE;
            frozen_data_ready_ = false;
            publishState();
            return;
        }

        double dt = std::abs((last_cloud_msg_.header.stamp - last_camera_msg_.header.stamp).toSec());
        if (dt > kTimestampToleranceSec) {
            ROS_WARN_THROTTLE(2.0,
                              "[neck_target_pose_computation] Frozen data timestamp mismatch "
                              "(cloud=%.6f, camera_pose=%.6f, dt=%.6fs > %.6fs) -- waiting for "
                              "an associated pair; not computing.",
                              last_cloud_msg_.header.stamp.toSec(),
                              last_camera_msg_.header.stamp.toSec(), dt, kTimestampToleranceSec);
            return;  // transient: the two latched topics may update in either order
        }

        if (frozen_data_ready_ && last_cloud_msg_.header.stamp == accepted_session_stamp_) {
            return;  // already-processed session, nothing new
        }

        // New (or first) associated frozen-data session.
        pcl::PointCloud<pcl::PointXYZ>::Ptr new_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(last_cloud_msg_, *new_cloud);
        std::vector<int> index_map;
        pcl::removeNaNFromPointCloud(*new_cloud, *new_cloud, index_map);

        if (static_cast<int>(new_cloud->size()) < minimum_cloud_point_count_) {
            ROS_ERROR("[neck_target_pose_computation] Point cloud conversion failed: only %zu "
                      "finite points (< minimum_cloud_point_count=%d).",
                      new_cloud->size(), minimum_cloud_point_count_);
            state_ = State::ERROR_STATE;
            frozen_data_ready_ = false;
            publishState();
            return;
        }

        try {
            kdtree_->setInputCloud(new_cloud);
        } catch (const std::exception& e) {
            ROS_ERROR("[neck_target_pose_computation] Kd-tree construction failed: %s", e.what());
            state_ = State::ERROR_STATE;
            frozen_data_ready_ = false;
            publishState();
            return;
        }

        cloud_ = new_cloud;
        camera_origin_ = Eigen::Vector3d(last_camera_msg_.pose.position.x,
                                          last_camera_msg_.pose.position.y,
                                          last_camera_msg_.pose.position.z);
        accepted_session_stamp_ = last_cloud_msg_.header.stamp;
        bool was_ready = frozen_data_ready_;
        frozen_data_ready_ = true;

        clearSelections();
        if (was_ready) {
            ROS_INFO("[neck_target_pose_computation] New frozen point cloud received (stamp=%.6f, "
                     "%zu points). Previous selections and candidate pose invalidated.",
                     accepted_session_stamp_.toSec(), cloud_->size());
        } else {
            ROS_INFO("[neck_target_pose_computation] Frozen data validated (stamp=%.6f, %zu "
                     "points, camera_origin=[%.4f, %.4f, %.4f]).",
                     accepted_session_stamp_.toSec(), cloud_->size(), camera_origin_.x(),
                     camera_origin_.y(), camera_origin_.z());
        }

        state_ = State::WAIT_TARGET;
        publishState();
    }

    void clearSelections() {
        have_target_ = have_head_ = have_foot_ = false;
        pending_robot_target_valid_ = false;
    }

    void currentEECallback(const lwr_controllers::PoseRPY::ConstPtr& msg) {
        current_ee_ = *msg;
        have_current_ee_ = true;
    }

    // ── lightweight confirmation gate: a POSE_READY candidate is held here
    //    until this fires, then sent exactly once. No ARM step, no separate
    //    re-validation -- the candidate was already fully validated in
    //    runComputing(). ───────────────────────────────────────────────────
    void confirmCallback(const std_msgs::Empty::ConstPtr&) {
        if (state_ != State::POSE_READY || !pending_robot_target_valid_) {
            ROS_WARN("[neck_target_pose_computation] Confirm received but no candidate is "
                     "awaiting confirmation (state=%s); ignored.",
                     stateToString(state_).c_str());
            return;
        }
        pub_robot_target_.publish(pending_robot_target_);
        pending_robot_target_valid_ = false;
        ROS_WARN("[neck_target_pose_computation] Candidate confirmed. PUBLISHED "
                 "/ee_cartesian_target pos=(%.4f, %.4f, %.4f) rpy=(%.4f, %.4f, %.4f)",
                 pending_robot_target_.position.x, pending_robot_target_.position.y,
                 pending_robot_target_.position.z, pending_robot_target_.orientation.roll,
                 pending_robot_target_.orientation.pitch, pending_robot_target_.orientation.yaw);
        publishResult(true, "Candidate confirmed; target published to /ee_cartesian_target.");
        state_ = State::TARGET_SENT;
        publishState();
    }

    // ── PoseStamped -> lwr_controllers/PoseRPY conversion, ZYX convention
    //    (matches ultrasound_traj_cartesian_node.cpp's R_target build) ────
    bool convertToPoseRPY(const Eigen::Isometry3d& T_flange, lwr_controllers::PoseRPY& out,
                          std::string& reason) {
        const Eigen::Matrix3d& R = T_flange.linear();
        double sy = std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2));
        if (block_publication_near_gimbal_lock_ && sy < gimbal_lock_epsilon_) {
            reason = "Candidate lies near an Euler singularity (pitch near +-90 deg); blocking "
                     "publication because the existing robot program is not known to handle it "
                     "safely";
            return false;
        }

        double roll_a, pitch_a, yaw_a, roll_b, pitch_b, yaw_b;
        extractZYXPrincipal(R, roll_a, pitch_a, yaw_a);
        extractZYXAlternate(R, roll_b, pitch_b, yaw_b);

        bool a_valid = (rpyToRotation(roll_a, pitch_a, yaw_a) - R).norm() < euler_roundtrip_tolerance_;
        bool b_valid = (rpyToRotation(roll_b, pitch_b, yaw_b) - R).norm() < euler_roundtrip_tolerance_;
        if (!a_valid && !b_valid) {
            reason = "Euler conversion produced invalid values (round-trip reconstruction failed)";
            return false;
        }

        double roll = roll_a, pitch = pitch_a, yaw = yaw_a;
        bool use_b = false;
        if (a_valid && b_valid && have_current_ee_) {
            double closeness_a = angleCloseness(roll_a, pitch_a, yaw_a, current_ee_.orientation.roll,
                                                 current_ee_.orientation.pitch,
                                                 current_ee_.orientation.yaw);
            double closeness_b = angleCloseness(roll_b, pitch_b, yaw_b, current_ee_.orientation.roll,
                                                 current_ee_.orientation.pitch,
                                                 current_ee_.orientation.yaw);
            use_b = closeness_b < closeness_a;
        } else if (!a_valid && b_valid) {
            use_b = true;
        }
        if (use_b) {
            roll = roll_b; pitch = pitch_b; yaw = yaw_b;
        }

        out.id = 0;  // 0 = full pose (position + orientation); matches the
                     // convention ultrasound_traj_cartesian_node.cpp forwards
                     // downstream regardless of this field's value.
        out.position.x = T_flange.translation().x();
        out.position.y = T_flange.translation().y();
        out.position.z = T_flange.translation().z();
        out.orientation.roll = roll;
        out.orientation.pitch = pitch;
        out.orientation.yaw = yaw;
        return true;
    }

    // ── click handling ───────────────────────────────────────────────────
    void clickCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
        if (state_ != State::WAIT_TARGET && state_ != State::WAIT_HEAD &&
            state_ != State::WAIT_FOOT) {
            ROS_WARN_THROTTLE(2.0,
                              "[neck_target_pose_computation] Ignoring click: not accepting "
                              "selections in state '%s'.",
                              stateToString(state_).c_str());
            return;
        }
        if (msg->header.frame_id != base_frame_id_) {
            publishResult(false, "Clicked point has incorrect frame (got '" +
                                      msg->header.frame_id + "', expected '" + base_frame_id_ +
                                      "'). Set RViz's Fixed Frame to '" + base_frame_id_ + "'.");
            return;
        }
        Eigen::Vector3d p_click(msg->point.x, msg->point.y, msg->point.z);
        if (!vec3Finite(p_click)) {
            publishResult(false, "Clicked point is not finite; ignored.");
            return;
        }

        pcl::PointXYZ query(static_cast<float>(p_click.x()), static_cast<float>(p_click.y()),
                            static_cast<float>(p_click.z()));
        std::vector<int> idx(1);
        std::vector<float> sq_dist(1);
        if (kdtree_->nearestKSearch(query, 1, idx, sq_dist) < 1) {
            publishResult(false, "Clicked point is too far from the surface (no nearest point "
                                 "found).");
            return;
        }
        double dist = std::sqrt(sq_dist[0]);
        if (dist > maximum_snap_distance_) {
            publishResult(false, "Clicked point is too far from the surface (dist=" +
                                     std::to_string(dist) +
                                     " m > maximum_snap_distance=" +
                                     std::to_string(maximum_snap_distance_) +
                                     " m). Click closer to a visible surface point.");
            return;  // state unchanged, per module2.txt section 11
        }
        Eigen::Vector3d p_snapped = cloud_->points[idx[0]].getVector3fMap().cast<double>();

        if (state_ == State::WAIT_TARGET) {
            target_snapped_ = p_snapped;
            target_snap_dist_ = dist;
            have_target_ = true;
            pub_target_point_.publish(toPointStamped(p_snapped, base_frame_id_, ros::Time::now()));
            publishResult(true, "Target point accepted (snap_dist=" + std::to_string(dist) + " m).");
            state_ = State::WAIT_HEAD;
            publishState();
        } else if (state_ == State::WAIT_HEAD) {
            head_point_ = refineReferencePoint(p_snapped);
            head_snap_dist_ = dist;
            have_head_ = true;
            pub_head_point_.publish(toPointStamped(head_point_, base_frame_id_, ros::Time::now()));
            publishResult(true, "Head-side point accepted (snap_dist=" + std::to_string(dist) + " m).");
            state_ = State::WAIT_FOOT;
            publishState();
        } else {  // WAIT_FOOT
            foot_point_ = refineReferencePoint(p_snapped);
            foot_snap_dist_ = dist;
            have_foot_ = true;
            pub_foot_point_.publish(toPointStamped(foot_point_, base_frame_id_, ros::Time::now()));
            publishResult(true, "Foot-side point accepted (snap_dist=" + std::to_string(dist) + " m).");
            state_ = State::COMPUTING;
            publishState();
            runComputing();
        }
    }

    // Radius-search centroid refinement for head/foot reference points
    // (module2.txt section 12). Falls back to the raw snapped point if the
    // neighbourhood is too small -- this is not a rejection.
    Eigen::Vector3d refineReferencePoint(const Eigen::Vector3d& snapped) {
        pcl::PointXYZ query(static_cast<float>(snapped.x()), static_cast<float>(snapped.y()),
                            static_cast<float>(snapped.z()));
        std::vector<int> idx;
        std::vector<float> sq_dist;
        int n = kdtree_->radiusSearch(query, reference_centroid_radius_, idx, sq_dist);
        if (n < minimum_reference_neighbour_count_) {
            ROS_WARN("[neck_target_pose_computation] Reference neighbourhood too small (n=%d < "
                     "min=%d); using the raw snapped point instead of a centroid.",
                     n, minimum_reference_neighbour_count_);
            return snapped;
        }
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (int i : idx) {
            sum += cloud_->points[i].getVector3fMap().cast<double>();
        }
        return sum / static_cast<double>(n);
    }

    // ── reset / undo ─────────────────────────────────────────────────────
    void resetCallback(const std_msgs::Empty::ConstPtr&) {
        if (!frozen_data_ready_) {
            ROS_WARN("[neck_target_pose_computation] Ignoring reset: no valid frozen data yet.");
            return;
        }
        bool was_active = (state_ == State::POSE_READY || state_ == State::TARGET_SENT);
        clearSelections();
        state_ = State::WAIT_TARGET;
        if (was_active) {
            publishResult(false, "Candidate pose invalidated by explicit reset.");
        }
        publishState();
        ROS_INFO("[neck_target_pose_computation] Selection reset. State: WAIT_TARGET (frozen "
                 "cloud retained).");
    }

    void undoCallback(const std_msgs::Empty::ConstPtr&) {
        switch (state_) {
            case State::WAIT_HEAD:
                have_target_ = false;
                state_ = State::WAIT_TARGET;
                break;
            case State::WAIT_FOOT:
                have_head_ = false;
                state_ = State::WAIT_HEAD;
                break;
            case State::POSE_READY:
                have_foot_ = false;
                pending_robot_target_valid_ = false;
                state_ = State::WAIT_FOOT;
                publishResult(false, "Candidate pose invalidated by undo.");
                break;
            default:
                ROS_WARN("[neck_target_pose_computation] Ignoring undo: not applicable in state "
                         "'%s'.",
                         stateToString(state_).c_str());
                return;
        }
        publishState();
    }

    void enterInvalidSelection(const std::string& reason) {
        publishResult(false, reason);
        state_ = State::INVALID_SELECTION;
        publishState();
        ROS_WARN("[neck_target_pose_computation] INVALID_SELECTION: %s", reason.c_str());
        // Simplest recovery behaviour (module2.txt section 9.7): clear all
        // three points and return to WAIT_TARGET.
        clearSelections();
        state_ = State::WAIT_TARGET;
        publishState();
    }

    // ── COMPUTING: PCA plane fit, orientation, safe pose, flange pose ────
    void runComputing() {
        pcl::PointXYZ target_query(static_cast<float>(target_snapped_.x()),
                                   static_cast<float>(target_snapped_.y()),
                                   static_cast<float>(target_snapped_.z()));
        std::vector<int> idx;
        std::vector<float> sq_dist;
        int n_local = kdtree_->radiusSearch(target_query, local_surface_radius_, idx, sq_dist);
        if (n_local < minimum_local_point_count_) {
            enterInvalidSelection("Local surface neighbourhood contains too few points (n=" +
                                  std::to_string(n_local) + " < minimum_local_point_count=" +
                                  std::to_string(minimum_local_point_count_) + ").");
            return;
        }

        Eigen::Vector4f centroid4f;
        Eigen::Matrix3f covariance_f;
        pcl::computeMeanAndCovarianceMatrix(*cloud_, idx, covariance_f, centroid4f);
        Eigen::Vector3d centroid = centroid4f.head<3>().cast<double>();
        Eigen::Matrix3d covariance = covariance_f.cast<double>();

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(covariance);
        if (es.info() != Eigen::Success) {
            enterInvalidSelection("PCA eigendecomposition failed.");
            return;
        }
        Eigen::Vector3d eigenvalues = es.eigenvalues();  // ascending: lambda0 <= lambda1 <= lambda2
        Eigen::Matrix3d eigenvectors = es.eigenvectors();
        if (!vec3Finite(eigenvalues) || !eigenvectors.allFinite()) {
            enterInvalidSelection("PCA eigendecomposition failed (non-finite result).");
            return;
        }
        if (eigenvalues(2) < 1e-12) {
            enterInvalidSelection("Local point distribution is degenerate (all eigenvalues "
                                  "near zero).");
            return;
        }
        if ((eigenvalues(1) - eigenvalues(0)) <= minimum_eigenvalue_separation_ * eigenvalues(2)) {
            enterInvalidSelection(
                "Local point distribution is degenerate (eigenvalue separation " +
                std::to_string(eigenvalues(1) - eigenvalues(0)) + " <= minimum_eigenvalue_separation*"
                "lambda2=" + std::to_string(minimum_eigenvalue_separation_ * eigenvalues(2)) +
                "; neighbourhood is line-like, not surface-like).");
            return;
        }

        Eigen::Vector3d n = eigenvectors.col(0);
        double n_norm = n.norm();
        if (n_norm < 1e-9 || !vec3Finite(n)) {
            enterInvalidSelection("PCA eigendecomposition failed (near-zero normal vector).");
            return;
        }
        n /= n_norm;

        // ── plane-quality RMS residual (module2.txt section 15) ──────────
        double sum_sq = 0.0;
        for (int i : idx) {
            Eigen::Vector3d p = cloud_->points[i].getVector3fMap().cast<double>();
            double d = n.dot(p - centroid);
            sum_sq += d * d;
        }
        double rms = std::sqrt(sum_sq / static_cast<double>(n_local));
        if (rms > maximum_plane_rms_error_) {
            enterInvalidSelection("Plane residual exceeds threshold (rms=" + std::to_string(rms) +
                                  " m > maximum_plane_rms_error=" +
                                  std::to_string(maximum_plane_rms_error_) + " m).");
            return;
        }

        // ── corrected surface point (project target onto the plane) ──────
        Eigen::Vector3d p_s = target_snapped_ - n * n.dot(target_snapped_ - centroid);
        double projection_distance = (p_s - target_snapped_).norm();
        if (projection_distance > maximum_target_projection_distance_) {
            enterInvalidSelection("Target projection distance exceeds threshold (d=" +
                                  std::to_string(projection_distance) +
                                  " m > maximum_target_projection_distance=" +
                                  std::to_string(maximum_target_projection_distance_) + " m).");
            return;
        }

        // ── orient normal toward the frozen camera origin ─────────────────
        Eigen::Vector3d v_C = camera_origin_ - p_s;
        if (v_C.norm() < 1e-9) {
            enterInvalidSelection("Surface normal cannot be oriented (camera-to-surface vector "
                                  "has near-zero length).");
            return;
        }
        if (n.dot(v_C) < 0.0) n = -n;
        if (n.dot(v_C) <= 0.0) {
            enterInvalidSelection("Surface normal cannot be oriented (normal does not point "
                                  "toward the camera after correction).");
            return;
        }
        Eigen::Vector3d n_out = n;

        // ── head-to-foot direction ─────────────────────────────────────────
        Eigen::Vector3d h = head_point_ - foot_point_;
        double d_head_foot = h.norm();
        if (d_head_foot < minimum_head_foot_distance_) {
            enterInvalidSelection("Head-side and foot-side points are too close (d=" +
                                  std::to_string(d_head_foot) +
                                  " m < minimum_head_foot_distance=" +
                                  std::to_string(minimum_head_foot_distance_) + " m).");
            return;
        }
        if (d_head_foot > maximum_head_foot_distance_) {
            enterInvalidSelection("Head-side and foot-side points are implausibly far apart (d=" +
                                  std::to_string(d_head_foot) +
                                  " m > maximum_head_foot_distance=" +
                                  std::to_string(maximum_head_foot_distance_) +
                                  " m); one point may belong to an unrelated surface.");
            return;
        }
        Eigen::Vector3d h_hat = h / d_head_foot;

        // ── project head direction onto the local tangent plane ──────────
        Eigen::Vector3d y_tilde = h_hat - (h_hat.dot(n_out)) * n_out;
        double s_y = y_tilde.norm();
        if (s_y < minimum_tangent_projection_norm_) {
            enterInvalidSelection("Head direction projection is too small (s_y=" +
                                  std::to_string(s_y) + " < minimum_tangent_projection_norm=" +
                                  std::to_string(minimum_tangent_projection_norm_) +
                                  "); head-to-foot direction is nearly parallel to the surface "
                                  "normal.");
            return;
        }
        Eigen::Vector3d y_P = y_tilde / s_y;
        if (y_P.dot(h_hat) <= 0.0) {
            enterInvalidSelection("Head direction projection is too small (direction reversed "
                                  "during projection).");
            return;
        }

        // ── probe axes (default convention: +Y long, +Z beam, +X short) ──
        Eigen::Vector3d z_P = -n_out;
        Eigen::Vector3d x_P_raw = y_P.cross(z_P);
        double x_norm = x_P_raw.norm();
        if (x_norm < 1e-9) {
            enterInvalidSelection("Probe axes cannot be normalized (long axis and beam axis are "
                                  "nearly parallel).");
            return;
        }
        Eigen::Vector3d x_P = x_P_raw / x_norm;
        // Recalculate the long axis to remove numerical non-orthogonality.
        Eigen::Vector3d y_P_final_raw = z_P.cross(x_P);
        double y_norm = y_P_final_raw.norm();
        if (y_norm < 1e-9) {
            enterInvalidSelection("Probe axes cannot be normalized (re-orthogonalized long axis "
                                  "is near-zero).");
            return;
        }
        Eigen::Vector3d y_P_final = y_P_final_raw / y_norm;
        if (y_P_final.dot(h_hat) <= 0.0) {
            enterInvalidSelection("Probe axes cannot be normalized (long axis reversed after "
                                  "orthogonalization).");
            return;
        }

        Eigen::Matrix3d R_P;
        R_P.col(0) = x_P;
        R_P.col(1) = y_P_final;
        R_P.col(2) = z_P;
        std::string rot_reason;
        if (!rotationValid(R_P, orthogonality_tolerance_, rotation_determinant_tolerance_,
                           rot_reason)) {
            enterInvalidSelection("Probe rotation matrix is invalid: " + rot_reason);
            return;
        }

        // ── safe pre-contact position ──────────────────────────────────────
        if (!(safe_offset_ > 0.0)) {
            enterInvalidSelection("Probe rotation matrix is invalid (safe_offset parameter must "
                                  "be positive; got " + std::to_string(safe_offset_) + ").");
            return;
        }
        Eigen::Vector3d p_P_target = p_s + safe_offset_ * n_out;
        if (!vec3Finite(p_P_target)) {
            enterInvalidSelection("Target flange pose is invalid (non-finite safe position).");
            return;
        }
        if ((p_P_target - p_s).dot(n_out) <= 0.0) {
            enterInvalidSelection("Target flange pose is invalid (safe position is not outside "
                                  "the surface along the outward normal).");
            return;
        }
        double safe_dist_actual = (p_P_target - p_s).norm();
        if (std::abs(safe_dist_actual - safe_offset_) > 1e-6) {
            enterInvalidSelection("Target flange pose is invalid (safe distance " +
                                  std::to_string(safe_dist_actual) + " m does not match "
                                  "safe_offset=" + std::to_string(safe_offset_) + " m).");
            return;
        }

        Eigen::Isometry3d B_T_P_target = Eigen::Isometry3d::Identity();
        B_T_P_target.linear() = R_P;
        B_T_P_target.translation() = p_P_target;

        // ── flange pose: E_T_P is always a valid rigid transform by
        //    construction (identity rotation + finite translation), so this
        //    is unconditional -- the defensive check below guards against a
        //    coding mistake, not an expected runtime failure. ──────────────
        Eigen::Isometry3d B_T_E_target = B_T_P_target * E_T_P_.inverse();
        std::string flange_rot_reason;
        bool finite_ok = B_T_E_target.translation().allFinite() &&
                         B_T_E_target.rotation().allFinite();
        if (!finite_ok ||
            !rotationValid(B_T_E_target.rotation(), orthogonality_tolerance_,
                           rotation_determinant_tolerance_, flange_rot_reason)) {
            enterInvalidSelection("Target flange pose is invalid" +
                                  (finite_ok ? (": " + flange_rot_reason) : " (non-finite)."));
            return;
        }

        // ── convert the candidate flange pose to the robot command message
        //    before publishing anything: if this fails (Euler singularity or
        //    a failed round-trip check), treat the candidate as invalid
        //    rather than publishing partial results. ───────────────────────
        lwr_controllers::PoseRPY robot_target_msg;
        std::string convert_reason;
        if (!convertToPoseRPY(B_T_E_target, robot_target_msg, convert_reason)) {
            enterInvalidSelection("Target flange pose is invalid (" + convert_reason + ").");
            return;
        }

        // ── all checks passed: publish and enter POSE_READY ───────────────
        ros::Time stamp = ros::Time::now();
        pub_corrected_point_.publish(toPointStamped(p_s, base_frame_id_, stamp));
        pub_normal_.publish(toVector3Stamped(n_out, base_frame_id_, stamp));
        pub_head_foot_dir_.publish(toVector3Stamped(h_hat, base_frame_id_, stamp));
        pub_long_axis_.publish(toVector3Stamped(y_P_final, base_frame_id_, stamp));
        pub_probe_pose_.publish(toPoseStamped(B_T_P_target, base_frame_id_, stamp));
        pub_flange_pose_.publish(toPoseStamped(B_T_E_target, base_frame_id_, stamp));

        // Hold the converted robot command pending explicit confirmation --
        // it is not published here. See confirmCallback().
        pending_robot_target_ = robot_target_msg;
        pending_robot_target_valid_ = true;

        if (publish_local_patch_) {
            pcl::PointCloud<pcl::PointXYZ> patch;
            patch.reserve(idx.size());
            for (int i : idx) patch.push_back(cloud_->points[i]);
            sensor_msgs::PointCloud2 patch_msg;
            pcl::toROSMsg(patch, patch_msg);
            patch_msg.header.frame_id = base_frame_id_;
            patch_msg.header.stamp = stamp;
            pub_local_patch_.publish(patch_msg);
        }

        std::ostringstream oss;
        oss << "success=true"
            << " target_snap_dist=" << target_snap_dist_ << " head_snap_dist=" << head_snap_dist_
            << " foot_snap_dist=" << foot_snap_dist_ << " head_foot_distance=" << d_head_foot
            << " local_neighbour_count=" << n_local << " eigenvalues=[" << eigenvalues(0) << ","
            << eigenvalues(1) << "," << eigenvalues(2) << "]"
            << " plane_rms_residual=" << rms << " target_projection_distance="
            << projection_distance << " tangent_projection_norm=" << s_y
            << " safe_offset=" << safe_offset_
            << " probe_tool_length_m=" << probe_tool_length_m_;
        std_msgs::String result_msg;
        result_msg.data = oss.str();
        pub_result_.publish(result_msg);

        state_ = State::POSE_READY;
        publishState();
        ROS_INFO("[neck_target_pose_computation] State: POSE_READY. Candidate awaiting "
                 "confirmation on '%s'. %s", confirm_topic_.c_str(), oss.str().c_str());
    }

    // ── status ───────────────────────────────────────────────────────────
    static std::string stateToString(State s) {
        switch (s) {
            case State::WAITING_FOR_FROZEN_DATA: return "WAITING_FOR_FROZEN_DATA";
            case State::WAIT_TARGET: return "WAIT_TARGET";
            case State::WAIT_HEAD: return "WAIT_HEAD";
            case State::WAIT_FOOT: return "WAIT_FOOT";
            case State::COMPUTING: return "COMPUTING";
            case State::POSE_READY: return "POSE_READY";
            case State::TARGET_SENT: return "TARGET_SENT";
            case State::INVALID_SELECTION: return "INVALID_SELECTION";
            case State::ERROR_STATE: return "ERROR";
        }
        return "UNKNOWN";
    }

    void publishState() {
        std_msgs::String msg;
        msg.data = stateToString(state_);
        pub_state_.publish(msg);
    }

    void publishResult(bool success, const std::string& text) {
        std_msgs::String msg;
        msg.data = std::string("success=") + (success ? "true" : "false") + " message=\"" + text +
                   "\"";
        pub_result_.publish(msg);
        if (!success) ROS_WARN("[neck_target_pose_computation] %s", text.c_str());
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "neck_target_pose_computation_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    try {
        NeckTargetPoseComputationNode node(nh, pnh);
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL("[neck_target_pose_computation] Fatal startup error: %s", e.what());
        return 1;
    }
    return 0;
}
