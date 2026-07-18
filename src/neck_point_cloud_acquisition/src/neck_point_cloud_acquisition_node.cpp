/*
 * neck_point_cloud_acquisition_node.cpp
 *
 * Module 1: RealSense neck-surface point-cloud acquisition and freezing.
 *
 * Responsibilities (see module1.txt for the full specification):
 *   1. Load the eye-in-hand hand-eye calibration (E_T_C) from a YAML file,
 *      determining the stored transform's direction from its own recorded
 *      parent_frame/child_frame metadata rather than from the file name or
 *      a hardcoded key name.
 *   2. Subscribe to the current end-effector pose (B_T_E) and require at
 *      least one valid sample before any capture is allowed.
 *   3. On an explicit capture command, acquire a sequence of depth (+
 *      optional color) frames from a RealSense camera via librealsense2
 *      while monitoring that the robot remains stationary.
 *   4. Fuse the sequence with a per-pixel median filter, deproject to 3-D
 *      using the RealSense SDK, transform into the robot base frame with
 *      B_T_C = B_T_E * E_T_C, crop/downsample/denoise with PCL, and publish
 *      a single latched sensor_msgs/PointCloud2 on /neck_point_cloud_frozen.
 *   5. Hold that cloud unchanged until an explicit reset + recapture.
 *
 * This node performs NO RViz-click handling, NO surface-normal estimation,
 * NO head/foot direction or probe-pose computation, and NEVER publishes
 * /ee_cartesian_target or any robot motion command.
 *
 * Topic in  : /cartesian_position/pose/end_effector (lwr_controllers/PoseRPY)
 * Topic in  : /neck_point_cloud/capture             (std_msgs/Empty)
 * Topic in  : /neck_point_cloud/reset               (std_msgs/Empty)
 * Topic out : /neck_point_cloud_frozen              (sensor_msgs/PointCloud2, latched)
 * Topic out : /neck_point_cloud/state               (std_msgs/String, latched)
 * Topic out : /neck_point_cloud/capture_result       (std_msgs/String, latched)
 * Topic out : /neck_point_cloud_debug (optional)     (sensor_msgs/PointCloud2)
 * Topic out : /realsense_pose_in_base (optional)     (geometry_msgs/PoseStamped, latched)
 */

#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PoseStamped.h>
#include <lwr_controllers/PoseRPY.h>

#include <librealsense2/rs.hpp>

#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <boost/filesystem.hpp>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/filter.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {

// Internal sanity threshold: a captured frame is rejected outright if fewer
// than this many pixels contain valid depth (guards against a lens cap, a
// completely out-of-range scene, or a corrupted frame). This is deliberately
// not a ROS parameter -- it is a coarse per-frame sanity gate, not a tuning
// knob; final output density is governed by minimum_output_point_count.
constexpr int kMinValidPixelsPerFrame = 500;

bool allFinite(const Eigen::MatrixXd& m) {
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            if (!std::isfinite(m(i, j))) return false;
    return true;
}

// ── Hand-eye calibration loading ────────────────────────────────────────
// Same field-name-based (not filename-based, not key-name-based) direction
// inference as eye_in_hand_target_acquisition/eye_in_hand_target_node.cpp,
// with additional explicit validity checks required by module1.txt section 6
// (rotation-matrix orthogonality/determinant, translation-magnitude bound).
struct CalibTransform {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    std::string parent_frame;
    std::string child_frame;
    std::string key_name;
};

bool tryParseTransformNode(const std::string& key, const YAML::Node& node,
                           double max_translation_m, CalibTransform& out) {
    if (!node.IsMap()) return false;
    if (!node["parent_frame"] || !node["child_frame"] || !node["translation_xyz_m"]) {
        return false;  // not a transform node
    }

    out.key_name = key;
    out.parent_frame = node["parent_frame"].as<std::string>();
    out.child_frame = node["child_frame"].as<std::string>();

    if (!node["translation_xyz_m"].IsSequence() || node["translation_xyz_m"].size() != 3) {
        throw std::runtime_error("Calibration entry '" + key +
                                  "' has an invalid translation_xyz_m field "
                                  "(expected a 3-element sequence).");
    }
    Eigen::Vector3d t;
    for (int i = 0; i < 3; ++i) t(i) = node["translation_xyz_m"][i].as<double>();
    if (!allFinite(t)) {
        throw std::runtime_error("Calibration entry '" + key +
                                  "' contains a non-finite translation value.");
    }
    if (t.norm() > max_translation_m) {
        throw std::runtime_error(
            "Calibration entry '" + key + "' translation magnitude (" +
            std::to_string(t.norm()) +
            " m) exceeds the physically-reasonable bound for a hand-mounted "
            "camera (max_translation_m=" + std::to_string(max_translation_m) + ").");
    }

    bool have_quat = node["quaternion_xyzw"] && node["quaternion_xyzw"].IsSequence() &&
                     node["quaternion_xyzw"].size() == 4;
    bool have_matrix = node["matrix_4x4"] && node["matrix_4x4"].IsSequence() &&
                       node["matrix_4x4"].size() == 4;
    if (!have_quat && !have_matrix) {
        throw std::runtime_error("Calibration entry '" + key +
                                  "' has no supported rotation representation "
                                  "(expected quaternion_xyzw or matrix_4x4).");
    }

    Eigen::Matrix3d R_quat = Eigen::Matrix3d::Identity();
    if (have_quat) {
        double qx = node["quaternion_xyzw"][0].as<double>();
        double qy = node["quaternion_xyzw"][1].as<double>();
        double qz = node["quaternion_xyzw"][2].as<double>();
        double qw = node["quaternion_xyzw"][3].as<double>();
        Eigen::Vector4d qv(qx, qy, qz, qw);
        if (!allFinite(qv)) {
            throw std::runtime_error("Calibration entry '" + key +
                                      "' contains a non-finite quaternion value.");
        }
        double norm = qv.norm();
        if (norm < 1e-6) {
            throw std::runtime_error("Calibration entry '" + key +
                                      "' quaternion_xyzw has near-zero norm.");
        }
        if (std::abs(norm - 1.0) > 1e-2) {
            throw std::runtime_error("Calibration entry '" + key +
                                      "' quaternion_xyzw is not normalised (|q| = " +
                                      std::to_string(norm) + ").");
        }
        Eigen::Quaterniond q(qw, qx, qy, qz);
        R_quat = q.normalized().toRotationMatrix();
    }

    Eigen::Matrix3d R_matrix = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_matrix = Eigen::Vector3d::Zero();
    if (have_matrix) {
        Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
        for (int r = 0; r < 4; ++r) {
            if (!node["matrix_4x4"][r].IsSequence() || node["matrix_4x4"][r].size() != 4) {
                throw std::runtime_error("Calibration entry '" + key +
                                          "' has a malformed matrix_4x4 row.");
            }
            for (int c = 0; c < 4; ++c) M(r, c) = node["matrix_4x4"][r][c].as<double>();
        }
        if (!allFinite(M)) {
            throw std::runtime_error("Calibration entry '" + key +
                                      "' matrix_4x4 contains non-finite values.");
        }
        R_matrix = M.block<3, 3>(0, 0);
        t_matrix = M.block<3, 1>(0, 3);

        // Rotation-matrix validity: orthogonality and determinant +1 (rejects
        // reflections / corrupted matrices per module1.txt section 6).
        Eigen::Matrix3d should_be_I = R_matrix.transpose() * R_matrix;
        double orth_err = (should_be_I - Eigen::Matrix3d::Identity()).norm();
        double det = R_matrix.determinant();
        if (orth_err > 1e-3 || std::abs(det - 1.0) > 1e-3) {
            throw std::runtime_error(
                "Calibration entry '" + key +
                "' matrix_4x4 rotation block is not a valid rotation matrix "
                "(orthogonality_err=" + std::to_string(orth_err) +
                ", det=" + std::to_string(det) + ").");
        }
    }

    if (have_quat && have_matrix) {
        double rot_err = (R_quat - R_matrix).norm();
        double t_err = (t - t_matrix).norm();
        if (rot_err > 1e-3 || t_err > 1e-3) {
            throw std::runtime_error(
                "Calibration entry '" + key +
                "' is internally inconsistent: quaternion_xyzw and matrix_4x4 "
                "do not represent the same transform (rot_err=" +
                std::to_string(rot_err) + ", t_err=" + std::to_string(t_err) + ").");
        }
    }

    out.T.setIdentity();
    out.T.linear() = have_quat ? R_quat : R_matrix;
    out.T.translation() = t;
    return true;
}

// Loads E_T_C (end-effector <- camera) from the hand-eye calibration YAML.
// Direction is determined from the recorded parent_frame/child_frame values
// against the file's own hand_frame/color_optical_frame fields -- never from
// the file name and never from a hardcoded key name (the real file on this
// machine uses "H_T_C"/"C_T_H", not "end_effector_T_camera"/
// "camera_T_end_effector" as a filename-only reading might assume).
Eigen::Isometry3d loadHandEyeCalibration(const std::string& path, double max_translation_m,
                                          std::string& out_camera_frame,
                                          std::string& out_hand_frame) {
    if (!boost::filesystem::exists(path)) {
        throw std::runtime_error("Calibration file not found: " + path);
    }

    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const std::exception& e) {
        throw std::runtime_error("Failed to parse calibration YAML '" + path + "': " + e.what());
    }

    if (!root["hand_frame"] || !root["color_optical_frame"]) {
        throw std::runtime_error(
            "Calibration YAML field missing: required top-level fields 'hand_frame' "
            "and/or 'color_optical_frame' are absent.");
    }
    std::string hand_frame = root["hand_frame"].as<std::string>();
    std::string color_frame = root["color_optical_frame"].as<std::string>();

    std::vector<CalibTransform> candidates;
    for (YAML::const_iterator it = root.begin(); it != root.end(); ++it) {
        std::string key = it->first.as<std::string>();
        CalibTransform ct;
        if (tryParseTransformNode(key, it->second, max_translation_m, ct)) {
            candidates.push_back(ct);
        }
    }
    if (candidates.empty()) {
        throw std::runtime_error(
            "Calibration YAML field missing: no parsable rigid-transform entries found.");
    }

    for (const auto& ct : candidates) {
        if (ct.parent_frame == hand_frame && ct.child_frame == color_frame) {
            ROS_INFO("[neck_point_cloud_acquisition] Calibration entry '%s' identified as "
                     "E_T_C directly (parent='%s' == hand_frame, child='%s' == "
                     "color_optical_frame).",
                     ct.key_name.c_str(), ct.parent_frame.c_str(), ct.child_frame.c_str());
            out_camera_frame = color_frame;
            out_hand_frame = hand_frame;
            return ct.T;
        }
    }
    for (const auto& ct : candidates) {
        if (ct.parent_frame == color_frame && ct.child_frame == hand_frame) {
            ROS_INFO("[neck_point_cloud_acquisition] Calibration entry '%s' identified as "
                     "C_T_E (parent='%s' == color_optical_frame, child='%s' == "
                     "hand_frame); inverting to obtain E_T_C.",
                     ct.key_name.c_str(), ct.parent_frame.c_str(), ct.child_frame.c_str());
            out_camera_frame = color_frame;
            out_hand_frame = hand_frame;
            return ct.T.inverse();
        }
    }

    throw std::runtime_error(
        "Invalid hand-eye transformation: could not determine the transformation "
        "direction -- no calibration entry's parent_frame/child_frame pair matches "
        "(hand_frame='" + hand_frame + "', color_optical_frame='" + color_frame +
        "') in either order.");
}

// ZYX Euler convention (R = Rz(yaw) * Ry(pitch) * Rx(roll)), matching
// KDL::Rotation::RPY / GetRPY as used by the existing robot code
// (ultrasound_traj_cartesian_node.cpp, eye_in_hand_target_node.cpp). This
// convention was read from that existing code, not assumed.
Eigen::Isometry3d poseRPYtoIsometry(double x, double y, double z, double roll, double pitch,
                                     double yaw) {
    Eigen::Matrix3d R = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                             .toRotationMatrix();
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = R;
    T.translation() = Eigen::Vector3d(x, y, z);
    return T;
}

// Geodesic rotation angle between two rotation matrices, in radians. Used
// instead of naive roll/pitch/yaw subtraction so that stationarity checking
// is immune to Euler-angle wraparound (the observed EE roll is ~-3.13 rad,
// i.e. within ~0.01 rad of the +-pi wraparound boundary).
double rotationAngleDiffRad(const Eigen::Matrix3d& Ra, const Eigen::Matrix3d& Rb) {
    Eigen::Matrix3d Rrel = Ra.transpose() * Rb;
    double c = (Rrel.trace() - 1.0) / 2.0;
    c = std::max(-1.0, std::min(1.0, c));
    return std::acos(c);
}

float medianOfVector(std::vector<float>& v) {
    if (v.empty()) return 0.0f;
    std::sort(v.begin(), v.end());
    size_t n = v.size();
    if (n % 2 == 1) return v[n / 2];
    return 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

geometry_msgs::PoseStamped isometryToPoseStamped(const Eigen::Isometry3d& T,
                                                  const std::string& frame_id,
                                                  const ros::Time& stamp) {
    geometry_msgs::PoseStamped msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp = stamp;
    Eigen::Vector3d t = T.translation();
    Eigen::Quaterniond q(T.rotation());
    msg.pose.position.x = t.x();
    msg.pose.position.y = t.y();
    msg.pose.position.z = t.z();
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    return msg;
}

}  // namespace

// ─────────────────────────────────────────────────────────────────────────
class NeckPointCloudAcquisitionNode {
public:
    enum class State {
        INITIALIZING,
        WAITING_FOR_ROBOT_POSE,
        READY_TO_CAPTURE,
        CAPTURING,
        PROCESSING,
        FROZEN,
        ERROR_STATE
    };

    NeckPointCloudAcquisitionNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh), pnh_(pnh) {
        loadParams();

        pub_state_ = nh_.advertise<std_msgs::String>(state_topic_, 1, /*latch=*/true);
        pub_result_ =
            nh_.advertise<std_msgs::String>(capture_result_topic_, 1, /*latch=*/true);
        pub_frozen_ =
            nh_.advertise<sensor_msgs::PointCloud2>(frozen_cloud_topic_, 1, /*latch=*/true);
        pub_camera_pose_ =
            nh_.advertise<geometry_msgs::PoseStamped>(camera_pose_topic_, 1, /*latch=*/true);
        if (publish_debug_cloud_) {
            pub_debug_ = nh_.advertise<sensor_msgs::PointCloud2>(debug_cloud_topic_, 1, false);
        }

        // ── Calibration: unrecoverable failure -> node refuses to start ────
        try {
            E_T_C_ = loadHandEyeCalibration(calib_path_, max_calib_translation_m_,
                                            calib_camera_frame_, calib_hand_frame_);
            if (calib_camera_frame_ != camera_frame_id_) {
                throw std::runtime_error(
                    "Invalid hand-eye transformation: calibration file's camera frame ('" +
                    calib_camera_frame_ + "') does not match the configured camera_frame_id "
                    "('" + camera_frame_id_ +
                    "'). Module 1 requires the two to match because it deprojects "
                    "color-aligned depth using color intrinsics.");
            }
            calibration_loaded_ = true;
            Eigen::Vector3d t = E_T_C_.translation();
            Eigen::Quaterniond q(E_T_C_.rotation());
            ROS_INFO("[neck_point_cloud_acquisition] Loaded E_T_C: t=[%.6f, %.6f, %.6f] m, "
                     "q(xyzw)=[%.6f, %.6f, %.6f, %.6f], calibration camera frame='%s', "
                     "hand frame='%s'",
                     t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w(),
                     calib_camera_frame_.c_str(), calib_hand_frame_.c_str());
        } catch (const std::exception& e) {
            ROS_FATAL("[neck_point_cloud_acquisition] Calibration error: %s", e.what());
            throw;
        }

        state_ = State::INITIALIZING;
        publishState();

        // ── RealSense: per module1.txt 11.1, failure here is an
        //    unrecoverable initialization failure -> ERROR state ──────────
        try {
            setupRealSense();
            camera_ready_ = true;
        } catch (const std::exception& e) {
            ROS_ERROR("[neck_point_cloud_acquisition] RealSense initialisation failed: %s",
                      e.what());
            state_ = State::ERROR_STATE;
            last_error_ = e.what();
            publishState();
            camera_ready_ = false;
            sub_pose_ = nh_.subscribe(ee_pose_topic_, 10,
                                      &NeckPointCloudAcquisitionNode::poseCallback, this);
            sub_capture_ = nh_.subscribe(capture_topic_, 1,
                                         &NeckPointCloudAcquisitionNode::captureCallback, this);
            sub_reset_ = nh_.subscribe(reset_topic_, 1,
                                       &NeckPointCloudAcquisitionNode::resetCallback, this);
            return;
        }

        state_ = State::WAITING_FOR_ROBOT_POSE;
        publishState();
        ROS_INFO("[neck_point_cloud_acquisition] State: WAITING_FOR_ROBOT_POSE (waiting for "
                 "'%s').",
                 ee_pose_topic_.c_str());

        sub_pose_ = nh_.subscribe(ee_pose_topic_, 10, &NeckPointCloudAcquisitionNode::poseCallback,
                                   this);
        sub_capture_ = nh_.subscribe(capture_topic_, 1,
                                     &NeckPointCloudAcquisitionNode::captureCallback, this);
        sub_reset_ =
            nh_.subscribe(reset_topic_, 1, &NeckPointCloudAcquisitionNode::resetCallback, this);
    }

private:
    // ── ROS ──────────────────────────────────────────────────────────────
    ros::NodeHandle& nh_;
    ros::NodeHandle& pnh_;
    ros::Subscriber sub_pose_, sub_capture_, sub_reset_;
    ros::Publisher pub_state_, pub_result_, pub_frozen_, pub_camera_pose_, pub_debug_;

    // ── parameters ───────────────────────────────────────────────────────
    std::string calib_path_;
    std::string base_frame_id_, camera_frame_id_;
    double max_calib_translation_m_ = 1.0;

    int depth_width_ = 640, depth_height_ = 480, depth_fps_ = 30;
    bool enable_color_ = true;
    int color_width_ = 640, color_height_ = 480, color_fps_ = 30;
    double minimum_depth_ = 0.1, maximum_depth_ = 1.0;

    int capture_frame_count_ = 20;
    double capture_timeout_ = 15.0;
    int minimum_valid_frame_count_ = 10;

    double maximum_translation_change_ = 0.0015;  // metres
    double maximum_rotation_change_ = 0.0131;      // radians (~0.75 deg)
    double robot_pose_timeout_ = 0.5;              // seconds

    double workspace_min_x_ = -1.0, workspace_max_x_ = 1.0;
    double workspace_min_y_ = -1.0, workspace_max_y_ = 1.0;
    double workspace_min_z_ = -0.2, workspace_max_z_ = 1.5;
    double voxel_leaf_size_ = 0.003;
    std::string outlier_filter_type_ = "statistical";
    int outlier_mean_k_ = 50;
    double outlier_stddev_mul_ = 1.0;
    double outlier_radius_ = 0.01;
    int outlier_min_neighbors_ = 5;
    int minimum_output_point_count_ = 500;

    std::string frozen_cloud_topic_ = "/neck_point_cloud_frozen";
    std::string state_topic_ = "/neck_point_cloud/state";
    std::string capture_result_topic_ = "/neck_point_cloud/capture_result";
    std::string camera_pose_topic_ = "/realsense_pose_in_base";
    bool publish_debug_cloud_ = true;
    std::string debug_cloud_topic_ = "/neck_point_cloud_debug";
    std::string ee_pose_topic_ = "/cartesian_position/pose/end_effector";
    std::string capture_topic_ = "/neck_point_cloud/capture";
    std::string reset_topic_ = "/neck_point_cloud/reset";

    // ── calibration state ────────────────────────────────────────────────
    Eigen::Isometry3d E_T_C_ = Eigen::Isometry3d::Identity();
    std::string calib_camera_frame_, calib_hand_frame_;
    bool calibration_loaded_ = false;

    // ── RealSense state ──────────────────────────────────────────────────
    rs2::pipeline pipe_;
    rs2::align align_to_color_{RS2_STREAM_COLOR};
    rs2_intrinsics color_intrinsics_{};
    bool camera_ready_ = false;

    // ── current end-effector pose (updated only from the single ROS spin
    //    thread; runCapture() interleaves ros::spinOnce() so no mutex is
    //    required) ─────────────────────────────────────────────────────────
    bool pose_received_ = false;
    double ee_x_ = 0, ee_y_ = 0, ee_z_ = 0, ee_roll_ = 0, ee_pitch_ = 0, ee_yaw_ = 0;
    ros::Time last_pose_stamp_;

    // ── state machine ────────────────────────────────────────────────────
    State state_ = State::INITIALIZING;
    std::string last_error_;
    sensor_msgs::PointCloud2 frozen_cloud_;
    bool has_frozen_cloud_ = false;

    struct FrameSample {
        int width = 0, height = 0;
        std::vector<float> depth_m;      // 0 = invalid at that pixel
        std::vector<uint8_t> color_rgb;  // only populated if enable_color_
        double ee_x = 0, ee_y = 0, ee_z = 0, ee_roll = 0, ee_pitch = 0, ee_yaw = 0;
        ros::Time stamp;
    };

    struct CaptureResult {
        bool success = false;
        std::string reason;
        int frames_requested = 0;
        int frames_valid = 0;
        int output_points = 0;
        ros::Time representative_pose_stamp;
        ros::Time cloud_stamp;
    };

    // ─────────────────────────────────────────────────────────────────────
    void loadParams() {
        pnh_.param<std::string>(
            "hand_eye_calibration_file", calib_path_,
            "/home/wu/extrinsic_calibration_eye_in_hand_sessions/session_20260713_161415/"
            "extrinsic_calibration_eye_in_hand_result.yaml");
        // NOTE: the live TF tree on this machine roots at "lwr_base_link"
        // (parent "world"), not "base_link"/"base". The calibration YAML's
        // own "base_link" label is a synthetic frame name assigned at
        // calibration time by pose_to_tf_node.py from the very same
        // /cartesian_position/pose/end_effector topic Module 1 also reads --
        // it names the same physical frame, just differently. Verify against
        // your own RViz/TF setup before trusting this default.
        pnh_.param<std::string>("base_frame_id", base_frame_id_, "lwr_base_link");
        pnh_.param<std::string>("camera_frame_id", camera_frame_id_, "camera_color_optical_frame");
        pnh_.param("max_calibration_translation_m", max_calib_translation_m_, 1.0);

        pnh_.param("depth_width", depth_width_, depth_width_);
        pnh_.param("depth_height", depth_height_, depth_height_);
        pnh_.param("depth_fps", depth_fps_, depth_fps_);
        pnh_.param("enable_color", enable_color_, enable_color_);
        pnh_.param("color_width", color_width_, color_width_);
        pnh_.param("color_height", color_height_, color_height_);
        pnh_.param("color_fps", color_fps_, color_fps_);
        pnh_.param("minimum_depth", minimum_depth_, minimum_depth_);
        pnh_.param("maximum_depth", maximum_depth_, maximum_depth_);

        pnh_.param("capture_frame_count", capture_frame_count_, capture_frame_count_);
        pnh_.param("capture_timeout", capture_timeout_, capture_timeout_);
        pnh_.param("minimum_valid_frame_count", minimum_valid_frame_count_,
                   minimum_valid_frame_count_);

        pnh_.param("maximum_translation_change", maximum_translation_change_,
                   maximum_translation_change_);
        pnh_.param("maximum_rotation_change", maximum_rotation_change_,
                   maximum_rotation_change_);
        pnh_.param("robot_pose_timeout", robot_pose_timeout_, robot_pose_timeout_);

        pnh_.param("workspace_min_x", workspace_min_x_, workspace_min_x_);
        pnh_.param("workspace_max_x", workspace_max_x_, workspace_max_x_);
        pnh_.param("workspace_min_y", workspace_min_y_, workspace_min_y_);
        pnh_.param("workspace_max_y", workspace_max_y_, workspace_max_y_);
        pnh_.param("workspace_min_z", workspace_min_z_, workspace_min_z_);
        pnh_.param("workspace_max_z", workspace_max_z_, workspace_max_z_);
        pnh_.param("voxel_leaf_size", voxel_leaf_size_, voxel_leaf_size_);
        pnh_.param<std::string>("outlier_filter_type", outlier_filter_type_,
                                 outlier_filter_type_);
        pnh_.param("outlier_mean_k", outlier_mean_k_, outlier_mean_k_);
        pnh_.param("outlier_stddev_mul", outlier_stddev_mul_, outlier_stddev_mul_);
        pnh_.param("outlier_radius", outlier_radius_, outlier_radius_);
        pnh_.param("outlier_min_neighbors", outlier_min_neighbors_, outlier_min_neighbors_);
        pnh_.param("minimum_output_point_count", minimum_output_point_count_,
                   minimum_output_point_count_);

        pnh_.param<std::string>("frozen_cloud_topic", frozen_cloud_topic_, frozen_cloud_topic_);
        pnh_.param<std::string>("state_topic", state_topic_, state_topic_);
        pnh_.param<std::string>("capture_result_topic", capture_result_topic_,
                                 capture_result_topic_);
        pnh_.param<std::string>("camera_pose_topic", camera_pose_topic_, camera_pose_topic_);
        pnh_.param("publish_debug_cloud", publish_debug_cloud_, publish_debug_cloud_);
        pnh_.param<std::string>("debug_cloud_topic", debug_cloud_topic_, debug_cloud_topic_);
        pnh_.param<std::string>("ee_pose_topic", ee_pose_topic_, ee_pose_topic_);
        pnh_.param<std::string>("capture_topic", capture_topic_, capture_topic_);
        pnh_.param<std::string>("reset_topic", reset_topic_, reset_topic_);

        ROS_INFO("[neck_point_cloud_acquisition] base_frame_id='%s' camera_frame_id='%s'",
                 base_frame_id_.c_str(), camera_frame_id_.c_str());
    }

    // ── RealSense setup ──────────────────────────────────────────────────
    static bool streamSupported(const rs2::device& dev, rs2_stream stream_type, int w, int h,
                                 int fps, rs2_format fmt) {
        for (auto& sensor : dev.query_sensors()) {
            for (auto& sp : sensor.get_stream_profiles()) {
                if (sp.stream_type() != stream_type || sp.format() != fmt || sp.fps() != fps)
                    continue;
                if (auto vsp = sp.as<rs2::video_stream_profile>()) {
                    if (vsp.width() == w && vsp.height() == h) return true;
                }
            }
        }
        return false;
    }

    void setupRealSense() {
        rs2::context ctx;
        auto devices = ctx.query_devices();
        if (devices.size() == 0) {
            throw std::runtime_error("RealSense camera not detected.");
        }
        rs2::device dev = devices.front();
        ROS_INFO("[neck_point_cloud_acquisition] Found RealSense device: %s (S/N %s).",
                 dev.supports(RS2_CAMERA_INFO_NAME) ? dev.get_info(RS2_CAMERA_INFO_NAME) : "?",
                 dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER)
                     ? dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)
                     : "?");

        if (!streamSupported(dev, RS2_STREAM_DEPTH, depth_width_, depth_height_, depth_fps_,
                              RS2_FORMAT_Z16)) {
            throw std::runtime_error(
                "RealSense stream configuration failed: depth mode " +
                std::to_string(depth_width_) + "x" + std::to_string(depth_height_) + "@" +
                std::to_string(depth_fps_) + " Z16 not supported by the connected camera.");
        }
        if (!streamSupported(dev, RS2_STREAM_COLOR, color_width_, color_height_, color_fps_,
                              RS2_FORMAT_RGB8)) {
            throw std::runtime_error(
                "RealSense stream configuration failed: color mode " +
                std::to_string(color_width_) + "x" + std::to_string(color_height_) + "@" +
                std::to_string(color_fps_) +
                " RGB8 not supported by the connected camera. (The color stream is required "
                "internally even when enable_color=false, because the hand-eye calibration is "
                "expressed in the color optical frame and depth must be aligned to it.)");
        }

        rs2::config cfg;
        cfg.enable_stream(RS2_STREAM_DEPTH, depth_width_, depth_height_, RS2_FORMAT_Z16,
                           depth_fps_);
        cfg.enable_stream(RS2_STREAM_COLOR, color_width_, color_height_, RS2_FORMAT_RGB8,
                           color_fps_);

        rs2::pipeline_profile profile;
        try {
            profile = pipe_.start(cfg);
        } catch (const std::exception& e) {
            throw std::runtime_error(std::string("RealSense stream configuration failed: ") +
                                      e.what());
        }

        rs2::depth_sensor depth_sensor = profile.get_device().first<rs2::depth_sensor>();
        float depth_scale = depth_sensor.get_depth_scale();
        ROS_INFO("[neck_point_cloud_acquisition] RealSense pipeline started (depth %dx%d@%d, "
                 "color %dx%d@%d, depth_scale=%.6f m/unit).",
                 depth_width_, depth_height_, depth_fps_, color_width_, color_height_, color_fps_,
                 depth_scale);

        // Warm-up frames so auto-exposure settles before intrinsics/streams
        // are read and before any real capture begins.
        for (int i = 0; i < 30; ++i) pipe_.wait_for_frames();

        rs2::stream_profile color_sp = profile.get_stream(RS2_STREAM_COLOR);
        color_intrinsics_ = color_sp.as<rs2::video_stream_profile>().get_intrinsics();
        ROS_INFO("[neck_point_cloud_acquisition] Color intrinsics: fx=%.3f fy=%.3f ppx=%.3f "
                 "ppy=%.3f",
                 color_intrinsics_.fx, color_intrinsics_.fy, color_intrinsics_.ppx,
                 color_intrinsics_.ppy);
    }

    // ── robot pose ───────────────────────────────────────────────────────
    void poseCallback(const lwr_controllers::PoseRPY::ConstPtr& msg) {
        bool finite = std::isfinite(msg->position.x) && std::isfinite(msg->position.y) &&
                      std::isfinite(msg->position.z) && std::isfinite(msg->orientation.roll) &&
                      std::isfinite(msg->orientation.pitch) &&
                      std::isfinite(msg->orientation.yaw);
        if (!finite) {
            ROS_WARN_THROTTLE(5.0, "[neck_point_cloud_acquisition] Received non-finite "
                                    "end-effector pose; ignoring sample.");
            return;
        }
        ee_x_ = msg->position.x;
        ee_y_ = msg->position.y;
        ee_z_ = msg->position.z;
        ee_roll_ = msg->orientation.roll;
        ee_pitch_ = msg->orientation.pitch;
        ee_yaw_ = msg->orientation.yaw;
        last_pose_stamp_ = ros::Time::now();
        pose_received_ = true;

        if (state_ == State::WAITING_FOR_ROBOT_POSE) {
            state_ = State::READY_TO_CAPTURE;
            publishState();
            ROS_INFO("[neck_point_cloud_acquisition] Valid end-effector pose received. State: "
                     "READY_TO_CAPTURE (waiting for '%s').",
                     capture_topic_.c_str());
        }
    }

    bool poseValid(std::string& reason) const {
        if (!pose_received_) {
            reason = "Robot pose not received.";
            return false;
        }
        double age = (ros::Time::now() - last_pose_stamp_).toSec();
        if (age > robot_pose_timeout_) {
            reason = "Invalid robot pose: stale (age=" + std::to_string(age) + "s > " +
                      std::to_string(robot_pose_timeout_) + "s).";
            return false;
        }
        return true;
    }

    // ── capture / reset commands ─────────────────────────────────────────
    void captureCallback(const std_msgs::Empty::ConstPtr&) {
        if (state_ == State::ERROR_STATE) {
            ROS_WARN("[neck_point_cloud_acquisition] Ignoring capture request: node is in "
                     "ERROR state (%s).",
                     last_error_.c_str());
            return;
        }
        if (state_ != State::READY_TO_CAPTURE) {
            ROS_WARN("[neck_point_cloud_acquisition] Ignoring capture request: not in "
                     "READY_TO_CAPTURE (current state='%s').",
                     stateToString(state_).c_str());
            return;
        }
        runCapture();
    }

    void resetCallback(const std_msgs::Empty::ConstPtr&) {
        if (state_ != State::FROZEN) {
            ROS_WARN("[neck_point_cloud_acquisition] Ignoring reset request: no frozen cloud "
                     "to discard (current state='%s').",
                     stateToString(state_).c_str());
            return;
        }
        has_frozen_cloud_ = false;
        state_ = State::READY_TO_CAPTURE;
        publishState();
        ROS_INFO("[neck_point_cloud_acquisition] Frozen cloud discarded on explicit reset. "
                 "State: READY_TO_CAPTURE. (No new acquisition triggered automatically.)");
    }

    // ── single-frame capture ─────────────────────────────────────────────
    bool captureOneFrame(FrameSample& out, std::string& fail_reason) {
        rs2::frameset frames;
        try {
            if (!pipe_.try_wait_for_frames(&frames, 2000)) {
                fail_reason = "Depth frame timeout.";
                return false;
            }
        } catch (const std::exception& e) {
            fail_reason = std::string("RealSense frame capture error: ") + e.what();
            return false;
        }

        rs2::frameset aligned;
        try {
            aligned = align_to_color_.process(frames);
        } catch (const std::exception& e) {
            fail_reason = std::string("Depth-to-color alignment failed: ") + e.what();
            return false;
        }

        rs2::depth_frame depth_frame = aligned.get_depth_frame();
        rs2::video_frame color_frame = aligned.get_color_frame();
        if (!depth_frame || !color_frame) {
            fail_reason = "Depth or color frame missing after alignment.";
            return false;
        }

        int w = color_frame.get_width();
        int h = color_frame.get_height();
        if (w != color_width_ || h != color_height_) {
            fail_reason = "Frame dimensions do not match the configured profile.";
            return false;
        }

        out.width = w;
        out.height = h;
        out.depth_m.assign(static_cast<size_t>(w) * h, 0.0f);
        int valid_count = 0;
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                float d = depth_frame.get_distance(x, y);
                if (std::isfinite(d) && d > 0.0f && d >= minimum_depth_ && d <= maximum_depth_) {
                    out.depth_m[static_cast<size_t>(y) * w + x] = d;
                    ++valid_count;
                }
            }
        }
        if (valid_count < kMinValidPixelsPerFrame) {
            fail_reason = "Too few pixels contain valid depth (" + std::to_string(valid_count) +
                          " < " + std::to_string(kMinValidPixelsPerFrame) + ").";
            return false;
        }

        if (enable_color_) {
            const uint8_t* data = static_cast<const uint8_t*>(color_frame.get_data());
            out.color_rgb.assign(data, data + static_cast<size_t>(w) * h * 3);
        }

        out.ee_x = ee_x_;
        out.ee_y = ee_y_;
        out.ee_z = ee_z_;
        out.ee_roll = ee_roll_;
        out.ee_pitch = ee_pitch_;
        out.ee_yaw = ee_yaw_;
        out.stamp = ros::Time::now();
        return true;
    }

    // ── generic PCL preprocessing (crop -> voxel -> outlier -> NaN strip) ──
    template <typename PointT>
    void applyPreprocessing(typename pcl::PointCloud<PointT>::Ptr& cloud) {
        typename pcl::PointCloud<PointT>::Ptr cropped(new pcl::PointCloud<PointT>());
        pcl::CropBox<PointT> crop;
        crop.setInputCloud(cloud);
        crop.setMin(Eigen::Vector4f(static_cast<float>(workspace_min_x_),
                                     static_cast<float>(workspace_min_y_),
                                     static_cast<float>(workspace_min_z_), 1.0f));
        crop.setMax(Eigen::Vector4f(static_cast<float>(workspace_max_x_),
                                     static_cast<float>(workspace_max_y_),
                                     static_cast<float>(workspace_max_z_), 1.0f));
        crop.filter(*cropped);

        typename pcl::PointCloud<PointT>::Ptr downsampled(new pcl::PointCloud<PointT>());
        pcl::VoxelGrid<PointT> voxel;
        voxel.setInputCloud(cropped);
        voxel.setLeafSize(static_cast<float>(voxel_leaf_size_), static_cast<float>(voxel_leaf_size_),
                          static_cast<float>(voxel_leaf_size_));
        voxel.filter(*downsampled);

        typename pcl::PointCloud<PointT>::Ptr denoised(new pcl::PointCloud<PointT>());
        if (outlier_filter_type_ == "radius") {
            pcl::RadiusOutlierRemoval<PointT> ror;
            ror.setInputCloud(downsampled);
            ror.setRadiusSearch(outlier_radius_);
            ror.setMinNeighborsInRadius(outlier_min_neighbors_);
            ror.filter(*denoised);
        } else {
            pcl::StatisticalOutlierRemoval<PointT> sor;
            sor.setInputCloud(downsampled);
            sor.setMeanK(outlier_mean_k_);
            sor.setStddevMulThresh(outlier_stddev_mul_);
            sor.filter(*denoised);
        }

        std::vector<int> index_map;
        pcl::removeNaNFromPointCloud(*denoised, *cloud, index_map);
    }

    // ── full capture -> processing -> freeze sequence ────────────────────
    void runCapture() {
        CaptureResult result;
        result.frames_requested = capture_frame_count_;

        std::string pose_reason;
        if (!poseValid(pose_reason)) {
            failCapture(result, pose_reason);
            return;
        }

        state_ = State::CAPTURING;
        publishState();
        ROS_INFO("[neck_point_cloud_acquisition] State: CAPTURING (target %d frames, timeout "
                 "%.1fs)...",
                 capture_frame_count_, capture_timeout_);

        std::vector<FrameSample> samples;
        Eigen::Isometry3d T_first =
            poseRPYtoIsometry(ee_x_, ee_y_, ee_z_, ee_roll_, ee_pitch_, ee_yaw_);

        ros::Time t_start = ros::Time::now();
        int attempts = 0;
        int max_attempts = capture_frame_count_ * 5;
        while (static_cast<int>(samples.size()) < capture_frame_count_ &&
               (ros::Time::now() - t_start).toSec() < capture_timeout_ &&
               attempts < max_attempts) {
            ++attempts;
            FrameSample s;
            std::string frame_fail_reason;
            if (captureOneFrame(s, frame_fail_reason)) {
                samples.push_back(std::move(s));
            } else {
                ROS_WARN_THROTTLE(2.0, "[neck_point_cloud_acquisition] Frame rejected: %s",
                                  frame_fail_reason.c_str());
            }
            // Process any pending callbacks (pose updates, other topics) so
            // robot stationarity can genuinely be monitored *during*
            // acquisition rather than only before/after it.
            ros::spinOnce();
        }

        result.frames_valid = static_cast<int>(samples.size());
        if (result.frames_valid < minimum_valid_frame_count_) {
            state_ = State::READY_TO_CAPTURE;
            failCapture(result, "Too few valid depth frames (" +
                                    std::to_string(result.frames_valid) + " < " +
                                    std::to_string(minimum_valid_frame_count_) + ").");
            return;
        }

        state_ = State::PROCESSING;
        publishState();
        ROS_INFO("[neck_point_cloud_acquisition] State: PROCESSING (%d valid frames)...",
                 result.frames_valid);

        // ── robot stationarity check (geodesic, wraparound-safe) ─────────
        double max_translation = 0.0, max_rotation = 0.0;
        for (const auto& s : samples) {
            Eigen::Isometry3d T_s =
                poseRPYtoIsometry(s.ee_x, s.ee_y, s.ee_z, s.ee_roll, s.ee_pitch, s.ee_yaw);
            double dt = (T_s.translation() - T_first.translation()).norm();
            double dr = rotationAngleDiffRad(T_first.rotation(), T_s.rotation());
            max_translation = std::max(max_translation, dt);
            max_rotation = std::max(max_rotation, dr);
        }
        if (max_translation > maximum_translation_change_ ||
            max_rotation > maximum_rotation_change_) {
            state_ = State::READY_TO_CAPTURE;
            std::ostringstream oss;
            oss << "Robot moved during acquisition (max_translation=" << max_translation
                << " m > " << maximum_translation_change_
                << " m, or max_rotation=" << max_rotation << " rad > "
                << maximum_rotation_change_ << " rad).";
            failCapture(result, oss.str());
            return;
        }

        // ── representative pose: sample closest to the middle frame ──────
        size_t mid = samples.size() / 2;
        Eigen::Isometry3d T_B_E = poseRPYtoIsometry(samples[mid].ee_x, samples[mid].ee_y,
                                                     samples[mid].ee_z, samples[mid].ee_roll,
                                                     samples[mid].ee_pitch, samples[mid].ee_yaw);
        result.representative_pose_stamp = samples[mid].stamp;
        result.cloud_stamp = samples[mid].stamp;

        // ── per-pixel median depth fusion ─────────────────────────────────
        int w = samples[mid].width, h = samples[mid].height;
        std::vector<float> median_depth(static_cast<size_t>(w) * h, 0.0f);
        std::vector<float> buf;
        buf.reserve(samples.size());
        for (size_t idx = 0; idx < median_depth.size(); ++idx) {
            buf.clear();
            for (const auto& s : samples) {
                float d = s.depth_m[idx];
                if (d > 0.0f) buf.push_back(d);
            }
            median_depth[idx] = medianOfVector(buf);
        }

        // ── deproject to camera frame, transform to base frame ────────────
        Eigen::Isometry3d T_B_C = T_B_E * E_T_C_;
        {
            Eigen::Matrix3d Rchk = T_B_C.rotation();
            double det = Rchk.determinant();
            double orth_err = (Rchk.transpose() * Rchk - Eigen::Matrix3d::Identity()).norm();
            if (std::abs(det - 1.0) > 1e-2 || orth_err > 1e-2) {
                state_ = State::READY_TO_CAPTURE;
                failCapture(result, "Invalid base-frame transformation (B_T_C rotation "
                                     "determinant/orthogonality check failed).");
                return;
            }
        }

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_rgb(new pcl::PointCloud<pcl::PointXYZRGB>());
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>());
        int dropped_nonfinite = 0;
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                size_t idx = static_cast<size_t>(y) * w + x;
                float d = median_depth[idx];
                if (d <= 0.0f) continue;
                float pixel[2] = {static_cast<float>(x), static_cast<float>(y)};
                float point[3];
                rs2_deproject_pixel_to_point(point, &color_intrinsics_, pixel, d);
                Eigen::Vector3d p_C(point[0], point[1], point[2]);
                if (!allFinite(p_C)) {
                    ++dropped_nonfinite;
                    continue;
                }
                Eigen::Vector3d p_B = T_B_C * p_C;
                if (!allFinite(p_B)) {
                    ++dropped_nonfinite;
                    continue;
                }
                if (enable_color_) {
                    pcl::PointXYZRGB pt;
                    pt.x = static_cast<float>(p_B.x());
                    pt.y = static_cast<float>(p_B.y());
                    pt.z = static_cast<float>(p_B.z());
                    size_t cidx = idx * 3;
                    pt.r = samples[mid].color_rgb[cidx + 0];
                    pt.g = samples[mid].color_rgb[cidx + 1];
                    pt.b = samples[mid].color_rgb[cidx + 2];
                    cloud_rgb->push_back(pt);
                } else {
                    pcl::PointXYZ pt;
                    pt.x = static_cast<float>(p_B.x());
                    pt.y = static_cast<float>(p_B.y());
                    pt.z = static_cast<float>(p_B.z());
                    cloud_xyz->push_back(pt);
                }
            }
        }
        if (dropped_nonfinite > 0) {
            ROS_WARN("[neck_point_cloud_acquisition] Dropped %d non-finite point(s) during "
                     "deprojection/transform.",
                     dropped_nonfinite);
        }

        size_t pre_crop_count = enable_color_ ? cloud_rgb->size() : cloud_xyz->size();
        if (pre_crop_count == 0) {
            state_ = State::READY_TO_CAPTURE;
            failCapture(result, "Too few points after filtering (no valid depth points "
                                 "survived deprojection).");
            return;
        }

        if (publish_debug_cloud_) {
            sensor_msgs::PointCloud2 debug_msg;
            if (enable_color_) {
                pcl::toROSMsg(*cloud_rgb, debug_msg);
            } else {
                pcl::toROSMsg(*cloud_xyz, debug_msg);
            }
            debug_msg.header.frame_id = base_frame_id_;
            debug_msg.header.stamp = result.cloud_stamp;
            pub_debug_.publish(debug_msg);
        }

        sensor_msgs::PointCloud2 output_msg;
        if (enable_color_) {
            applyPreprocessing<pcl::PointXYZRGB>(cloud_rgb);
            result.output_points = static_cast<int>(cloud_rgb->size());
            pcl::toROSMsg(*cloud_rgb, output_msg);
        } else {
            applyPreprocessing<pcl::PointXYZ>(cloud_xyz);
            result.output_points = static_cast<int>(cloud_xyz->size());
            pcl::toROSMsg(*cloud_xyz, output_msg);
        }

        if (result.output_points < minimum_output_point_count_) {
            state_ = State::READY_TO_CAPTURE;
            failCapture(result, "Too few points after filtering (" +
                                    std::to_string(result.output_points) + " < " +
                                    std::to_string(minimum_output_point_count_) + ").");
            return;
        }

        output_msg.header.frame_id = base_frame_id_;
        output_msg.header.stamp = result.cloud_stamp;

        frozen_cloud_ = output_msg;
        has_frozen_cloud_ = true;
        pub_frozen_.publish(frozen_cloud_);
        pub_camera_pose_.publish(isometryToPoseStamped(T_B_C, base_frame_id_, result.cloud_stamp));

        state_ = State::FROZEN;
        result.success = true;
        result.reason = "OK";
        publishState();
        publishResult(result);
        ROS_INFO("[neck_point_cloud_acquisition] State: FROZEN. Published %d points on '%s' "
                 "(frame_id='%s').",
                 result.output_points, frozen_cloud_topic_.c_str(), base_frame_id_.c_str());
    }

    void failCapture(CaptureResult& result, const std::string& reason) {
        result.success = false;
        result.reason = reason;
        publishState();
        publishResult(result);
        ROS_WARN("[neck_point_cloud_acquisition] Capture failed: %s", reason.c_str());
    }

    void publishResult(const CaptureResult& r) {
        std::ostringstream oss;
        oss << "success=" << (r.success ? "true" : "false") << " reason=\"" << r.reason << "\""
            << " frames_requested=" << r.frames_requested << " frames_valid=" << r.frames_valid
            << " output_points=" << r.output_points << " representative_pose_stamp="
            << r.representative_pose_stamp.toSec() << " cloud_stamp=" << r.cloud_stamp.toSec();
        std_msgs::String msg;
        msg.data = oss.str();
        pub_result_.publish(msg);
    }

    static std::string stateToString(State s) {
        switch (s) {
            case State::INITIALIZING: return "INITIALIZING";
            case State::WAITING_FOR_ROBOT_POSE: return "WAITING_FOR_ROBOT_POSE";
            case State::READY_TO_CAPTURE: return "READY_TO_CAPTURE";
            case State::CAPTURING: return "CAPTURING";
            case State::PROCESSING: return "PROCESSING";
            case State::FROZEN: return "FROZEN";
            case State::ERROR_STATE: return "ERROR";
        }
        return "UNKNOWN";
    }

    void publishState() {
        std_msgs::String msg;
        msg.data = stateToString(state_);
        pub_state_.publish(msg);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "neck_point_cloud_acquisition_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    try {
        NeckPointCloudAcquisitionNode node(nh, pnh);
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL("[neck_point_cloud_acquisition] Fatal startup error: %s", e.what());
        return 1;
    }
    return 0;
}
