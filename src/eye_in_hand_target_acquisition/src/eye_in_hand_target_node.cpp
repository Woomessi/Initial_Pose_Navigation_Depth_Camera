/*
 * eye_in_hand_target_node.cpp
 *
 * Open-loop "capture - calculate - move" target acquisition for an
 * eye-in-hand RealSense camera mounted on a KUKA LWR 4+ end-effector.
 *
 * The node:
 *   1. Loads a hand-eye calibration result (T_E_C) from a YAML file.
 *   2. Streams color+depth from a RealSense camera via librealsense2,
 *      aligns depth to color, and detects a chessboard pattern.
 *   3. Deprojects the chessboard-centre pixel into the camera frame
 *      (p_C_target) using the RealSense SDK.
 *   4. Transforms p_C_target into the robot base frame using the current
 *      end-effector pose (T_B_E) and the hand-eye calibration (T_E_C):
 *         p_B_target = T_B_E * T_E_C * p_C_target
 *   5. Applies a fixed +Z (base frame) safety offset and copies the current
 *      end-effector orientation to form the desired absolute end-effector
 *      pose.
 *   6. Latches this pose on a single successful acquisition (triggered by a
 *      ROS service) and publishes it once (latched) on /ee_cartesian_target
 *      for the existing ultrasound_traj_cartesian_node to execute.
 *
 * This node performs NO trajectory generation and NEVER publishes directly
 * to /lwr/one_task_inverse_kinematics/command.
 *
 * Topic in  : /cartesian_position/pose/end_effector (lwr_controllers/PoseRPY)
 * Topic out : /ee_cartesian_target                  (lwr_controllers/PoseRPY)
 * Services  : ~acquire (std_srvs/Trigger), ~reset (std_srvs/Trigger)
 */

#include <ros/ros.h>
#include <std_srvs/Trigger.h>
#include <lwr_controllers/PoseRPY.h>

#include <librealsense2/rs.hpp>

#include <opencv2/opencv.hpp>

#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <boost/filesystem.hpp>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// ─────────────────────────────────────────────────────────────────────────
// Small helper: a parsed rigid-transform YAML node together with the frame
// names it was recorded against (parent_frame = destination, child_frame =
// source, following the tf convention T_parent_child : p_parent = T * p_child)
// ─────────────────────────────────────────────────────────────────────────
struct CalibTransform {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    std::string parent_frame;
    std::string child_frame;
    std::string key_name;
};

static bool allFinite(const Eigen::MatrixXd& m) {
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            if (!std::isfinite(m(i, j))) return false;
    return true;
}

// Parses one candidate transform sub-node (must contain parent_frame,
// child_frame, translation_xyz_m and either quaternion_xyzw or matrix_4x4).
// Throws std::runtime_error with a descriptive message on any problem.
static bool tryParseTransformNode(const std::string& key,
                                   const YAML::Node& node,
                                   CalibTransform& out) {
    if (!node.IsMap()) return false;
    if (!node["parent_frame"] || !node["child_frame"] ||
        !node["translation_xyz_m"]) {
        return false;  // not a transform node
    }

    out.key_name = key;
    out.parent_frame = node["parent_frame"].as<std::string>();
    out.child_frame = node["child_frame"].as<std::string>();

    // ── translation (metres — key name states the unit explicitly) ────────
    if (!node["translation_xyz_m"].IsSequence() ||
        node["translation_xyz_m"].size() != 3) {
        throw std::runtime_error("Calibration entry '" + key +
                                  "' has an invalid translation_xyz_m field "
                                  "(expected a 3-element sequence).");
    }
    Eigen::Vector3d t;
    for (int i = 0; i < 3; ++i) {
        t(i) = node["translation_xyz_m"][i].as<double>();
    }
    if (!allFinite(t)) {
        throw std::runtime_error("Calibration entry '" + key +
                                  "' contains a non-finite translation value.");
    }

    // ── rotation: prefer quaternion_xyzw, cross-check against matrix_4x4 ───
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
        double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (std::abs(norm - 1.0) > 1e-2) {
            throw std::runtime_error(
                "Calibration entry '" + key +
                "' quaternion_xyzw is not normalised (|q| = " +
                std::to_string(norm) + ").");
        }
        Eigen::Quaterniond q(qw, qx, qy, qz);  // Eigen ctor order: w,x,y,z
        R_quat = q.normalized().toRotationMatrix();
    }

    Eigen::Matrix3d R_matrix = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_matrix = Eigen::Vector3d::Zero();
    if (have_matrix) {
        Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
        for (int r = 0; r < 4; ++r) {
            if (!node["matrix_4x4"][r].IsSequence() ||
                node["matrix_4x4"][r].size() != 4) {
                throw std::runtime_error("Calibration entry '" + key +
                                          "' has a malformed matrix_4x4 row.");
            }
            for (int c = 0; c < 4; ++c) {
                M(r, c) = node["matrix_4x4"][r][c].as<double>();
            }
        }
        if (!allFinite(M)) {
            throw std::runtime_error("Calibration entry '" + key +
                                      "' matrix_4x4 contains non-finite values.");
        }
        R_matrix = M.block<3, 3>(0, 0);
        t_matrix = M.block<3, 1>(0, 3);
    }

    // Cross-validate quaternion-derived rotation against the matrix rotation
    // when both are present; this catches inconsistent / corrupted files.
    if (have_quat && have_matrix) {
        double rot_err = (R_quat - R_matrix).norm();
        double t_err = (t - t_matrix).norm();
        if (rot_err > 1e-3 || t_err > 1e-3) {
            throw std::runtime_error(
                "Calibration entry '" + key +
                "' is internally inconsistent: quaternion_xyzw and matrix_4x4 "
                "do not represent the same transform (rot_err=" +
                std::to_string(rot_err) + ", t_err=" + std::to_string(t_err) +
                ").");
        }
    }

    out.T.setIdentity();
    out.T.linear() = have_quat ? R_quat : R_matrix;
    out.T.translation() = t;
    return true;
}

// Loads T_E_C (end-effector <- camera) from the hand-eye calibration YAML.
// Determines the transformation direction from the recorded parent_frame /
// child_frame metadata (never from the file name, never from a hardcoded
// key name), inverting if the file stores T_C_E instead.
static Eigen::Isometry3d loadHandEyeCalibration(const std::string& path,
                                                 std::string& out_camera_frame) {
    if (!boost::filesystem::exists(path)) {
        throw std::runtime_error("Hand-eye calibration file does not exist: " + path);
    }

    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const std::exception& e) {
        throw std::runtime_error("Failed to parse calibration YAML '" + path +
                                  "': " + e.what());
    }

    if (!root["hand_frame"] || !root["color_optical_frame"]) {
        throw std::runtime_error(
            "Calibration file is missing required top-level fields "
            "'hand_frame' and/or 'color_optical_frame'.");
    }
    std::string hand_frame = root["hand_frame"].as<std::string>();
    std::string color_frame = root["color_optical_frame"].as<std::string>();

    // Scan every top-level entry for something that looks like a rigid
    // transform (has parent_frame/child_frame/translation), regardless of
    // its key name.
    std::vector<CalibTransform> candidates;
    for (YAML::const_iterator it = root.begin(); it != root.end(); ++it) {
        std::string key = it->first.as<std::string>();
        CalibTransform ct;
        if (tryParseTransformNode(key, it->second, ct)) {
            candidates.push_back(ct);
        }
    }

    if (candidates.empty()) {
        throw std::runtime_error(
            "Calibration file contains no parsable rigid-transform entries.");
    }

    // Case A: parent == hand_frame, child == color_frame  =>  this IS T_E_C.
    // Case B: parent == color_frame, child == hand_frame  =>  this is T_C_E,
    //         invert it.
    for (const auto& ct : candidates) {
        if (ct.parent_frame == hand_frame && ct.child_frame == color_frame) {
            ROS_INFO("[eye_in_hand_target_node] Calibration entry '%s' identified as "
                     "T_E_C directly (parent='%s' == hand_frame, child='%s' == "
                     "color_optical_frame).",
                     ct.key_name.c_str(), ct.parent_frame.c_str(), ct.child_frame.c_str());
            out_camera_frame = color_frame;
            return ct.T;
        }
    }
    for (const auto& ct : candidates) {
        if (ct.parent_frame == color_frame && ct.child_frame == hand_frame) {
            ROS_INFO("[eye_in_hand_target_node] Calibration entry '%s' identified as "
                     "T_C_E (parent='%s' == color_optical_frame, child='%s' == "
                     "hand_frame); inverting to obtain T_E_C.",
                     ct.key_name.c_str(), ct.parent_frame.c_str(), ct.child_frame.c_str());
            out_camera_frame = color_frame;
            return ct.T.inverse();
        }
    }

    throw std::runtime_error(
        "Could not determine the hand-eye transformation direction: no "
        "calibration entry's parent_frame/child_frame pair matches "
        "(hand_frame='" + hand_frame + "', color_optical_frame='" + color_frame +
        "') in either order.");
}

// ─────────────────────────────────────────────────────────────────────────
class EyeInHandTargetNode {
public:
    EyeInHandTargetNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh), pnh_(pnh) {
        loadParams();

        // ── Hand-eye calibration: fatal on failure ─────────────────────────
        try {
            T_E_C_ = loadHandEyeCalibration(calib_path_, calib_camera_frame_);
            calibration_loaded_ = true;
            Eigen::Vector3d t = T_E_C_.translation();
            Eigen::Quaterniond q(T_E_C_.rotation());
            ROS_INFO("[eye_in_hand_target_node] Loaded T_E_C: t=[%.6f, %.6f, %.6f] m, "
                     "q(xyzw)=[%.6f, %.6f, %.6f, %.6f], calibration camera frame='%s'",
                     t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w(),
                     calib_camera_frame_.c_str());
        } catch (const std::exception& e) {
            ROS_FATAL("[eye_in_hand_target_node] Hand-eye calibration error: %s", e.what());
            throw;  // terminate node startup
        }

        // ── RealSense: recoverable failure — node stays alive but camera
        //    dependent services will be rejected ───────────────────────────
        try {
            setupRealSense();
            camera_ready_ = true;
        } catch (const std::exception& e) {
            ROS_ERROR("[eye_in_hand_target_node] RealSense initialisation failed: %s. "
                      "Node will keep running; acquisition requests will be rejected "
                      "until this is resolved and the node is restarted.",
                      e.what());
            camera_ready_ = false;
        }

        sub_pose_ = nh_.subscribe(ee_pose_topic_, 10, &EyeInHandTargetNode::poseCallback, this);
        pub_target_ = nh_.advertise<lwr_controllers::PoseRPY>(target_topic_, 1, /*latch=*/true);

        srv_acquire_ = pnh_.advertiseService("acquire", &EyeInHandTargetNode::acquireCallback, this);
        srv_reset_ = pnh_.advertiseService("reset", &EyeInHandTargetNode::resetCallback, this);

        if (publish_mode_ == "repeat") {
            repeat_timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(0.01, publish_rate_hz_)),
                                             &EyeInHandTargetNode::repeatPublishTimer, this);
        }

        if (visualize_) {
            // Keep the HighGUI window's event loop pumped (and show a live
            // preview when idle) between acquisitions. Without this, the
            // window only ever receives a waitKey() call during the brief
            // window of an ~acquire request and the window manager reports
            // it as unresponsive the rest of the time.
            preview_timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(1.0, visualize_rate_hz_)),
                                              &EyeInHandTargetNode::previewTimerCallback, this);
        }

        ROS_INFO("[eye_in_hand_target_node] Ready. State: WAITING_FOR_INPUTS. "
                 "Call the '%s/acquire' service once the chessboard is visible and the "
                 "robot is stationary.",
                 pnh_.getNamespace().c_str());
    }

private:
    enum class State { WAITING_INPUTS, IDLE, ACQUIRING, LATCHED };

    // ── ROS ────────────────────────────────────────────────────────────────
    ros::NodeHandle& nh_;
    ros::NodeHandle& pnh_;
    ros::Subscriber sub_pose_;
    ros::Publisher pub_target_;
    ros::ServiceServer srv_acquire_, srv_reset_;
    ros::Timer repeat_timer_;
    ros::Timer preview_timer_;

    // ── params ───────────────────────────────────────────────────────────
    std::string calib_path_;
    int chessboard_cols_ = 12, chessboard_rows_ = 9;
    double chessboard_pitch_m_ = 0.013;
    int color_w_ = 640, color_h_ = 480, color_fps_ = 30;
    int depth_w_ = 640, depth_h_ = 480, depth_fps_ = 30;
    int warmup_frames_ = 30;
    int depth_window_size_ = 7;
    int min_valid_depth_samples_ = 5;
    double min_valid_depth_m_ = 0.1, max_valid_depth_m_ = 2.0;
    std::string camera_color_frame_name_, camera_depth_frame_name_;
    std::string ee_pose_topic_, target_topic_;
    double ee_pose_timeout_sec_ = 0.5;
    double base_z_offset_m_ = 0.3;
    int num_observations_avg_ = 1;
    std::string publish_mode_ = "once";
    double publish_rate_hz_ = 1.0;
    bool visualize_ = false;
    double visualize_rate_hz_ = 15.0;
    std::string record_output_dir_;

    // ── calibration state ────────────────────────────────────────────────
    Eigen::Isometry3d T_E_C_ = Eigen::Isometry3d::Identity();
    std::string calib_camera_frame_;
    bool calibration_loaded_ = false;

    // ── RealSense state ──────────────────────────────────────────────────
    rs2::pipeline pipe_;
    rs2::align align_to_color_{RS2_STREAM_COLOR};
    bool camera_ready_ = false;

    // ── current end-effector pose ────────────────────────────────────────
    bool pose_received_ = false;
    double ee_x_ = 0, ee_y_ = 0, ee_z_ = 0;
    double ee_roll_ = 0, ee_pitch_ = 0, ee_yaw_ = 0;
    ros::Time last_pose_stamp_;

    // ── state machine ────────────────────────────────────────────────────
    State state_ = State::WAITING_INPUTS;
    lwr_controllers::PoseRPY latched_msg_;

    // ─────────────────────────────────────────────────────────────────────
    void loadParams() {
        pnh_.param<std::string>("calibration_yaml_path", calib_path_,
                                 "/home/wu/extrinsic_calibration_eye_in_hand_sessions/"
                                 "session_20260713_161415/"
                                 "extrinsic_calibration_eye_in_hand_result.yaml");
        pnh_.param("chessboard_cols", chessboard_cols_, chessboard_cols_);
        pnh_.param("chessboard_rows", chessboard_rows_, chessboard_rows_);
        pnh_.param("chessboard_pitch_m", chessboard_pitch_m_, chessboard_pitch_m_);
        pnh_.param("color_width", color_w_, color_w_);
        pnh_.param("color_height", color_h_, color_h_);
        pnh_.param("color_fps", color_fps_, color_fps_);
        pnh_.param("depth_width", depth_w_, depth_w_);
        pnh_.param("depth_height", depth_h_, depth_h_);
        pnh_.param("depth_fps", depth_fps_, depth_fps_);
        pnh_.param("warmup_frames", warmup_frames_, warmup_frames_);
        pnh_.param("depth_window_size", depth_window_size_, depth_window_size_);
        pnh_.param("min_valid_depth_samples", min_valid_depth_samples_, min_valid_depth_samples_);
        pnh_.param("min_valid_depth_m", min_valid_depth_m_, min_valid_depth_m_);
        pnh_.param("max_valid_depth_m", max_valid_depth_m_, max_valid_depth_m_);
        pnh_.param<std::string>("camera_color_frame_name", camera_color_frame_name_,
                                 "camera_color_optical_frame");
        pnh_.param<std::string>("camera_depth_frame_name", camera_depth_frame_name_,
                                 "camera_depth_optical_frame");
        pnh_.param<std::string>("ee_pose_topic", ee_pose_topic_,
                                 "/cartesian_position/pose/end_effector");
        pnh_.param<std::string>("target_topic", target_topic_, "/ee_cartesian_target");
        pnh_.param("ee_pose_timeout_sec", ee_pose_timeout_sec_, ee_pose_timeout_sec_);
        pnh_.param("base_z_offset_m", base_z_offset_m_, 0.3);
        pnh_.param("num_observations_avg", num_observations_avg_, num_observations_avg_);
        pnh_.param<std::string>("publish_mode", publish_mode_, "once");
        pnh_.param("publish_rate_hz", publish_rate_hz_, publish_rate_hz_);
        pnh_.param("visualize", visualize_, visualize_);
        pnh_.param("visualize_rate_hz", visualize_rate_hz_, visualize_rate_hz_);

        const char* home = std::getenv("HOME");
        std::string default_record_dir = (home ? std::string(home) : std::string("/tmp")) +
                                          "/eye_in_hand_target_records";
        pnh_.param<std::string>("record_output_dir", record_output_dir_, default_record_dir);

        if (depth_window_size_ % 2 == 0) {
            ROS_WARN("[eye_in_hand_target_node] depth_window_size (%d) is even; "
                     "incrementing to %d.",
                     depth_window_size_, depth_window_size_ + 1);
            depth_window_size_ += 1;
        }

        ROS_INFO("[eye_in_hand_target_node] base_z_offset_m = %.4f m, applied along the "
                 "POSITIVE robot base-frame Z axis.",
                 base_z_offset_m_);
    }

    // ── RealSense setup ──────────────────────────────────────────────────
    void setupRealSense() {
        rs2::context ctx;
        auto devices = ctx.query_devices();
        if (devices.size() == 0) {
            throw std::runtime_error("No RealSense device detected.");
        }
        rs2::device dev = devices.front();

        if (!streamSupported(dev, RS2_STREAM_COLOR, color_w_, color_h_, color_fps_, RS2_FORMAT_BGR8)) {
            throw std::runtime_error(
                "Requested color stream mode (" + std::to_string(color_w_) + "x" +
                std::to_string(color_h_) + "@" + std::to_string(color_fps_) +
                " BGR8) is not supported by the connected camera.");
        }
        if (!streamSupported(dev, RS2_STREAM_DEPTH, depth_w_, depth_h_, depth_fps_, RS2_FORMAT_Z16)) {
            throw std::runtime_error(
                "Requested depth stream mode (" + std::to_string(depth_w_) + "x" +
                std::to_string(depth_h_) + "@" + std::to_string(depth_fps_) +
                " Z16) is not supported by the connected camera.");
        }

        rs2::config cfg;
        cfg.enable_stream(RS2_STREAM_COLOR, color_w_, color_h_, RS2_FORMAT_BGR8, color_fps_);
        cfg.enable_stream(RS2_STREAM_DEPTH, depth_w_, depth_h_, RS2_FORMAT_Z16, depth_fps_);

        rs2::pipeline_profile profile = pipe_.start(cfg);

        rs2::depth_sensor depth_sensor = profile.get_device().first<rs2::depth_sensor>();
        float depth_scale = depth_sensor.get_depth_scale();
        ROS_INFO("[eye_in_hand_target_node] RealSense pipeline started "
                 "(color %dx%d@%d, depth %dx%d@%d, depth_scale=%.6f m/unit).",
                 color_w_, color_h_, color_fps_, depth_w_, depth_h_, depth_fps_, depth_scale);

        for (int i = 0; i < warmup_frames_; ++i) {
            pipe_.wait_for_frames();
        }
        ROS_INFO("[eye_in_hand_target_node] Discarded %d warm-up frames.", warmup_frames_);

        if (calib_camera_frame_ != camera_color_frame_name_ &&
            calib_camera_frame_ != camera_depth_frame_name_) {
            throw std::runtime_error(
                "Camera-frame definitions are inconsistent: calibration file frame '" +
                calib_camera_frame_ + "' matches neither the configured "
                "camera_color_frame_name ('" + camera_color_frame_name_ +
                "') nor camera_depth_frame_name ('" + camera_depth_frame_name_ + "').");
        }
    }

    static bool streamSupported(const rs2::device& dev, rs2_stream stream_type, int w, int h,
                                 int fps, rs2_format fmt) {
        for (auto& sensor : dev.query_sensors()) {
            for (auto& sp : sensor.get_stream_profiles()) {
                if (sp.stream_type() != stream_type || sp.format() != fmt || sp.fps() != fps) continue;
                if (auto vsp = sp.as<rs2::video_stream_profile>()) {
                    if (vsp.width() == w && vsp.height() == h) return true;
                }
            }
        }
        return false;
    }

    // ── pose callback ────────────────────────────────────────────────────
    void poseCallback(const lwr_controllers::PoseRPY::ConstPtr& msg) {
        bool finite = std::isfinite(msg->position.x) && std::isfinite(msg->position.y) &&
                      std::isfinite(msg->position.z) && std::isfinite(msg->orientation.roll) &&
                      std::isfinite(msg->orientation.pitch) && std::isfinite(msg->orientation.yaw);
        if (!finite) {
            ROS_WARN_THROTTLE(5.0, "[eye_in_hand_target_node] Received non-finite end-effector "
                                    "pose; ignoring sample.");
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

        if (state_ == State::WAITING_INPUTS && inputsReady()) {
            state_ = State::IDLE;
            ROS_INFO("[eye_in_hand_target_node] All inputs ready. State: IDLE (waiting for "
                     "acquisition trigger).");
        }
    }

    bool inputsReady() const { return calibration_loaded_ && camera_ready_ && pose_received_; }

    bool poseValid(std::string& reason) const {
        if (!pose_received_) {
            reason = "No end-effector pose has been received yet.";
            return false;
        }
        double age = (ros::Time::now() - last_pose_stamp_).toSec();
        if (age > ee_pose_timeout_sec_) {
            reason = "End-effector pose is stale (age=" + std::to_string(age) + "s > " +
                      std::to_string(ee_pose_timeout_sec_) + "s).";
            return false;
        }
        return true;
    }

    // ── ZYX Euler convention — must match ultrasound_traj_cartesian_node.cpp
    // (R = Rz(yaw) * Ry(pitch) * Rx(roll), i.e. KDL::Rotation::RPY / GetRPY) ─
    static Eigen::Isometry3d poseRPYtoIsometry(double x, double y, double z, double roll,
                                                double pitch, double yaw) {
        Eigen::Matrix3d R = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                                 .toRotationMatrix();
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = R;
        T.translation() = Eigen::Vector3d(x, y, z);
        return T;
    }

    // ── single-observation capture: detect chessboard, measure depth,
    //    deproject into the camera frame. Returns false + reason on failure.
    bool captureObservation(Eigen::Vector3d& p_C_target, std::string& fail_reason) {
        rs2::frameset frames;
        try {
            if (!pipe_.try_wait_for_frames(&frames, 2000)) {
                fail_reason = "Timed out waiting for RealSense frames.";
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

        rs2::video_frame color_frame = aligned.get_color_frame();
        rs2::depth_frame depth_frame = aligned.get_depth_frame();
        if (!color_frame || !depth_frame) {
            fail_reason = "Color or depth frame missing after alignment.";
            return false;
        }

        rs2::video_stream_profile color_profile = color_frame.get_profile().as<rs2::video_stream_profile>();
        rs2_intrinsics intr;
        try {
            intr = color_profile.get_intrinsics();
        } catch (const std::exception& e) {
            fail_reason = std::string("Camera intrinsics unavailable: ") + e.what();
            return false;
        }

        int w = color_frame.get_width();
        int h = color_frame.get_height();
        cv::Mat color_image(cv::Size(w, h), CV_8UC3, (void*)color_frame.get_data(), cv::Mat::AUTO_STEP);
        cv::Mat color_clone = color_image.clone();
        cv::Mat gray;
        cv::cvtColor(color_clone, gray, cv::COLOR_BGR2GRAY);

        std::vector<cv::Point2f> corners;
        cv::Size pattern_size(chessboard_cols_, chessboard_rows_);
        int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE |
                    cv::CALIB_CB_FAST_CHECK;
        bool found = cv::findChessboardCorners(gray, pattern_size, corners, flags);

        if (!found || (int)corners.size() != chessboard_cols_ * chessboard_rows_) {
            fail_reason = "Complete chessboard not detected.";
            if (visualize_) {
                cv::imshow("eye_in_hand_target_node", color_clone);
                cv::waitKey(1);
            }
            return false;
        }

        cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                          cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));

        double u_sum = 0.0, v_sum = 0.0;
        for (const auto& c : corners) {
            u_sum += c.x;
            v_sum += c.y;
        }
        double u_center = u_sum / corners.size();
        double v_center = v_sum / corners.size();

        // ── median depth over a small neighbourhood ────────────────────────
        int half = depth_window_size_ / 2;
        int cu = static_cast<int>(std::round(u_center));
        int cv_ = static_cast<int>(std::round(v_center));
        std::vector<float> samples;
        for (int dv = -half; dv <= half; ++dv) {
            for (int du = -half; du <= half; ++du) {
                int px = cu + du, py = cv_ + dv;
                if (px < 0 || px >= w || py < 0 || py >= h) continue;
                float d = depth_frame.get_distance(px, py);
                if (std::isfinite(d) && d > 0.0f && d >= min_valid_depth_m_ && d <= max_valid_depth_m_) {
                    samples.push_back(d);
                }
            }
        }
        if ((int)samples.size() < min_valid_depth_samples_) {
            fail_reason = "Too few valid depth samples near chessboard centre (" +
                           std::to_string(samples.size()) + " < " +
                           std::to_string(min_valid_depth_samples_) + ").";
            return false;
        }
        std::sort(samples.begin(), samples.end());
        float median_depth = samples[samples.size() / 2];
        if (samples.size() % 2 == 0) {
            median_depth = 0.5f * (samples[samples.size() / 2 - 1] + samples[samples.size() / 2]);
        }

        float pixel[2] = {static_cast<float>(u_center), static_cast<float>(v_center)};
        float point[3];
        rs2_deproject_pixel_to_point(point, &intr, pixel, median_depth);
        Eigen::Vector3d p_measured(point[0], point[1], point[2]);
        if (!allFinite(p_measured)) {
            fail_reason = "Deprojection produced non-finite values.";
            return false;
        }

        // ── ensure the deprojection frame matches the calibration frame ────
        if (calib_camera_frame_ == camera_color_frame_name_) {
            p_C_target = p_measured;
        } else {
            // Calibration was expressed in the depth optical frame: chain in
            // the factory-calibrated color->depth extrinsics rather than
            // silently treating the two optical frames as identical.
            try {
                rs2::video_stream_profile depth_profile =
                    depth_frame.get_profile().as<rs2::video_stream_profile>();
                rs2_extrinsics ext = color_profile.get_extrinsics_to(depth_profile);
                Eigen::Matrix3d R;
                R << ext.rotation[0], ext.rotation[3], ext.rotation[6], ext.rotation[1],
                    ext.rotation[4], ext.rotation[7], ext.rotation[2], ext.rotation[5],
                    ext.rotation[8];
                Eigen::Vector3d t(ext.translation[0], ext.translation[1], ext.translation[2]);
                p_C_target = R * p_measured + t;
            } catch (const std::exception& e) {
                fail_reason = std::string("Failed to obtain color->depth extrinsics: ") + e.what();
                return false;
            }
        }

        ROS_INFO("[eye_in_hand_target_node] Chessboard detected. centre_pixel=(%.2f, %.2f) "
                 "median_depth=%.4f m (n=%zu) p_C_target=[%.4f, %.4f, %.4f]",
                 u_center, v_center, median_depth, samples.size(), p_C_target.x(), p_C_target.y(),
                 p_C_target.z());

        if (visualize_) {
            cv::drawChessboardCorners(color_clone, pattern_size, corners, found);
            cv::circle(color_clone, cv::Point(cu, cv_), 6, cv::Scalar(0, 0, 255), 2);
            cv::putText(color_clone, stateLabel(),
                        cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
            cv::imshow("eye_in_hand_target_node", color_clone);
            cv::waitKey(1);
        }

        return true;
    }

    // ── acquisition service ──────────────────────────────────────────────
    bool acquireCallback(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
        if (state_ == State::LATCHED) {
            res.success = false;
            res.message = "Target already latched. Call ~reset first if you need to re-acquire.";
            ROS_WARN("[eye_in_hand_target_node] %s", res.message.c_str());
            return true;
        }
        if (!calibration_loaded_) {
            res.success = false;
            res.message = "Hand-eye calibration is not loaded.";
            return true;
        }
        if (!camera_ready_) {
            res.success = false;
            res.message = "RealSense camera is not available.";
            return true;
        }
        std::string pose_reason;
        if (!poseValid(pose_reason)) {
            res.success = false;
            res.message = "No valid current end-effector pose: " + pose_reason;
            return true;
        }

        state_ = State::ACQUIRING;
        ROS_INFO("[eye_in_hand_target_node] State: ACQUIRING (%d observation(s) to average)...",
                  num_observations_avg_);

        Eigen::Vector3d p_C_sum = Eigen::Vector3d::Zero();
        for (int i = 0; i < num_observations_avg_; ++i) {
            Eigen::Vector3d p_C_obs;
            std::string fail_reason;
            if (!captureObservation(p_C_obs, fail_reason)) {
                state_ = State::IDLE;
                res.success = false;
                res.message = "Acquisition failed on observation " + std::to_string(i + 1) + "/" +
                              std::to_string(num_observations_avg_) + ": " + fail_reason;
                ROS_WARN("[eye_in_hand_target_node] %s", res.message.c_str());
                return true;
            }
            p_C_sum += p_C_obs;
        }
        Eigen::Vector3d p_C_target = p_C_sum / static_cast<double>(num_observations_avg_);

        // ── snapshot the current end-effector pose used for this acquisition ─
        std::string pose_reason2;
        if (!poseValid(pose_reason2)) {
            state_ = State::IDLE;
            res.success = false;
            res.message = "End-effector pose became invalid during acquisition: " + pose_reason2;
            return true;
        }
        double ee_x = ee_x_, ee_y = ee_y_, ee_z = ee_z_;
        double ee_roll = ee_roll_, ee_pitch = ee_pitch_, ee_yaw = ee_yaw_;

        Eigen::Isometry3d T_B_E = poseRPYtoIsometry(ee_x, ee_y, ee_z, ee_roll, ee_pitch, ee_yaw);
        Eigen::Vector3d p_B_target = T_B_E * (T_E_C_ * p_C_target);

        if (!allFinite(p_B_target)) {
            state_ = State::IDLE;
            res.success = false;
            res.message = "Base-frame target contains invalid numeric values.";
            return true;
        }

        Eigen::Vector3d offset(0.0, 0.0, base_z_offset_m_);
        Eigen::Vector3d p_B_E_desired = p_B_target + offset;

        if (!allFinite(p_B_E_desired) || !std::isfinite(ee_roll) || !std::isfinite(ee_pitch) ||
            !std::isfinite(ee_yaw)) {
            state_ = State::IDLE;
            res.success = false;
            res.message = "Final desired pose contains invalid numeric values.";
            return true;
        }

        ROS_INFO("[eye_in_hand_target_node] -- Target computation --------------------");
        ROS_INFO("  p_C_target (camera frame)      = [%.6f, %.6f, %.6f] m", p_C_target.x(),
                 p_C_target.y(), p_C_target.z());
        ROS_INFO("  current EE pose (T_B_E)        = xyz=[%.6f, %.6f, %.6f] rpy=[%.6f, %.6f, %.6f]",
                 ee_x, ee_y, ee_z, ee_roll, ee_pitch, ee_yaw);
        {
            Eigen::Vector3d tec = T_E_C_.translation();
            ROS_INFO("  T_E_C translation              = [%.6f, %.6f, %.6f] m", tec.x(), tec.y(),
                     tec.z());
        }
        ROS_INFO("  p_B_target (base frame, pre-offset) = [%.6f, %.6f, %.6f] m", p_B_target.x(),
                 p_B_target.y(), p_B_target.z());
        ROS_INFO("  offset applied along POSITIVE base-frame Z: +%.4f m", base_z_offset_m_);
        ROS_INFO("  p_B_E_desired (final target)   = [%.6f, %.6f, %.6f] m", p_B_E_desired.x(),
                 p_B_E_desired.y(), p_B_E_desired.z());
        ROS_INFO("  orientation copied from current EE pose (unchanged).");

        latched_msg_.id = 0;
        latched_msg_.position.x = p_B_E_desired.x();
        latched_msg_.position.y = p_B_E_desired.y();
        latched_msg_.position.z = p_B_E_desired.z();
        latched_msg_.orientation.roll = ee_roll;
        latched_msg_.orientation.pitch = ee_pitch;
        latched_msg_.orientation.yaw = ee_yaw;

        saveRecord(ee_x, ee_y, ee_z, ee_roll, ee_pitch, ee_yaw, p_C_target, p_B_target, offset,
                   p_B_E_desired);

        state_ = State::LATCHED;
        pub_target_.publish(latched_msg_);
        ROS_INFO("[eye_in_hand_target_node] State: LATCHED -> PUBLISHED on '%s'.",
                 target_topic_.c_str());

        res.success = true;
        res.message = "Target acquired and latched.";
        return true;
    }

    bool resetCallback(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
        if (state_ != State::LATCHED) {
            res.success = true;
            res.message = "No latched target to reset.";
            return true;
        }
        state_ = State::IDLE;
        res.success = true;
        res.message = "Latched target cleared. State: IDLE. (No robot motion triggered.)";
        ROS_INFO("[eye_in_hand_target_node] %s", res.message.c_str());
        return true;
    }

    void repeatPublishTimer(const ros::TimerEvent&) {
        if (state_ == State::LATCHED) {
            pub_target_.publish(latched_msg_);
        }
    }

    std::string stateLabel() const {
        switch (state_) {
            case State::WAITING_INPUTS: return "WAITING_FOR_INPUTS";
            case State::IDLE: return "IDLE";
            case State::ACQUIRING: return "ACQUIRING";
            case State::LATCHED: return "LATCHED";
        }
        return "";
    }

    // Runs at visualize_rate_hz_ regardless of acquisition activity so the
    // HighGUI window's event loop is pumped continuously (otherwise the
    // window manager reports it as unresponsive between ~acquire calls,
    // since captureObservation() only calls waitKey() during an active
    // acquisition). Also shows a live debug preview while idle. This preview
    // never runs concurrently with captureObservation() — both are ROS
    // callbacks dispatched from the same single-threaded spinner — so there
    // is no concurrent access to the RealSense pipeline.
    void previewTimerCallback(const ros::TimerEvent&) {
        if (camera_ready_ && state_ != State::ACQUIRING) {
            rs2::frameset frames;
            if (pipe_.poll_for_frames(&frames)) {
                try {
                    rs2::frameset aligned = align_to_color_.process(frames);
                    rs2::video_frame color_frame = aligned.get_color_frame();
                    if (color_frame) {
                        int w = color_frame.get_width();
                        int h = color_frame.get_height();
                        cv::Mat img(cv::Size(w, h), CV_8UC3, (void*)color_frame.get_data(),
                                    cv::Mat::AUTO_STEP);
                        cv::Mat preview = img.clone();
                        cv::Mat gray;
                        cv::cvtColor(preview, gray, cv::COLOR_BGR2GRAY);
                        std::vector<cv::Point2f> corners;
                        cv::Size pattern_size(chessboard_cols_, chessboard_rows_);
                        int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE |
                                    cv::CALIB_CB_FAST_CHECK;
                        if (cv::findChessboardCorners(gray, pattern_size, corners, flags)) {
                            cv::drawChessboardCorners(preview, pattern_size, corners, true);
                            double u = 0.0, v = 0.0;
                            for (const auto& c : corners) {
                                u += c.x;
                                v += c.y;
                            }
                            u /= corners.size();
                            v /= corners.size();
                            cv::circle(preview,
                                       cv::Point(static_cast<int>(std::round(u)),
                                                 static_cast<int>(std::round(v))),
                                       6, cv::Scalar(0, 0, 255), 2);
                        }
                        cv::putText(preview, stateLabel(), cv::Point(10, 25),
                                    cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2);
                        cv::imshow("eye_in_hand_target_node", preview);
                    }
                } catch (const std::exception&) {
                    // Visualization is best-effort/debug-only; ignore transient errors
                    // (e.g. an occasional alignment hiccup) rather than disrupting
                    // acquisition, which does not depend on this preview.
                }
            }
        }
        cv::waitKey(1);
    }

    void saveRecord(double ee_x, double ee_y, double ee_z, double ee_roll, double ee_pitch,
                    double ee_yaw, const Eigen::Vector3d& p_C_target,
                    const Eigen::Vector3d& p_B_target, const Eigen::Vector3d& offset,
                    const Eigen::Vector3d& p_B_E_desired) {
        boost::system::error_code ec;
        boost::filesystem::create_directories(record_output_dir_, ec);
        if (ec) {
            ROS_WARN("[eye_in_hand_target_node] Could not create record output directory '%s': %s",
                     record_output_dir_.c_str(), ec.message().c_str());
            return;
        }

        std::time_t now = std::time(nullptr);
        char timebuf[32];
        std::strftime(timebuf, sizeof(timebuf), "%Y%m%d_%H%M%S", std::localtime(&now));
        std::string filename = record_output_dir_ + "/target_" + timebuf + ".yaml";

        YAML::Emitter out;
        out << YAML::BeginMap;
        out << YAML::Key << "acquisition_timestamp" << YAML::Value << timebuf;
        out << YAML::Key << "calibration_file_path" << YAML::Value << calib_path_;
        out << YAML::Key << "current_end_effector_pose" << YAML::Value << YAML::BeginMap;
        out << YAML::Key << "x" << YAML::Value << ee_x;
        out << YAML::Key << "y" << YAML::Value << ee_y;
        out << YAML::Key << "z" << YAML::Value << ee_z;
        out << YAML::Key << "roll" << YAML::Value << ee_roll;
        out << YAML::Key << "pitch" << YAML::Value << ee_pitch;
        out << YAML::Key << "yaw" << YAML::Value << ee_yaw;
        out << YAML::EndMap;

        out << YAML::Key << "camera_frame_target_point" << YAML::Value << YAML::Flow
            << YAML::BeginSeq << p_C_target.x() << p_C_target.y() << p_C_target.z() << YAML::EndSeq;
        out << YAML::Key << "base_frame_chessboard_centre" << YAML::Value << YAML::Flow
            << YAML::BeginSeq << p_B_target.x() << p_B_target.y() << p_B_target.z() << YAML::EndSeq;
        out << YAML::Key << "applied_offset_vector" << YAML::Value << YAML::Flow << YAML::BeginSeq
            << offset.x() << offset.y() << offset.z() << YAML::EndSeq;

        out << YAML::Key << "final_desired_end_effector_pose" << YAML::Value << YAML::BeginMap;
        out << YAML::Key << "position" << YAML::Value << YAML::Flow << YAML::BeginSeq
            << p_B_E_desired.x() << p_B_E_desired.y() << p_B_E_desired.z() << YAML::EndSeq;
        out << YAML::Key << "orientation_rpy" << YAML::Value << YAML::Flow << YAML::BeginSeq
            << ee_roll << ee_pitch << ee_yaw << YAML::EndSeq;
        out << YAML::EndMap;

        out << YAML::EndMap;

        std::ofstream fout(filename);
        if (!fout.is_open()) {
            ROS_WARN("[eye_in_hand_target_node] Could not open record file '%s' for writing.",
                     filename.c_str());
            return;
        }
        fout << out.c_str();
        fout.close();
        ROS_INFO("[eye_in_hand_target_node] Saved acquisition record to '%s'.", filename.c_str());
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "eye_in_hand_target_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    try {
        EyeInHandTargetNode node(nh, pnh);
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL("[eye_in_hand_target_node] Fatal startup error: %s", e.what());
        return 1;
    }
    return 0;
}
