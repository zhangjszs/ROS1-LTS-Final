#include "control_core/ebs_controller.hpp"
#include "control_core/high_controller.hpp"
#include "control_core/line_controller.hpp"
#include "control_core/skip_controller.hpp"
#include "control_core/test_controller.hpp"
#include "control_core/types.hpp"

#include <ros/ros.h>

#include <algorithm>
#include <clocale>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <autodrive_msgs/HUAT_CarState.h>
#include <autodrive_msgs/HUAT_PathLimits.h>
#include <autodrive_msgs/HUAT_PathLimitsV2.h>
#include <autodrive_msgs/HUAT_VehicleCmd.h>
#include <autodrive_msgs/diagnostics_helper.hpp>
#include <autodrive_msgs/topic_contract.hpp>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <fsd_common/control_mode.hpp>
#include <std_msgs/Bool.h>

namespace control_ros {

std::string DefaultCommandPath() {
  const char* home = std::getenv("HOME");
  if (home == nullptr || home[0] == '\0') {
    return "scripts/vehicle/autoStartGkj/command";
  }
  return std::string(home) + "/scripts/vehicle/autoStartGkj/command";
}

int ReadModeFromFile(const std::string& path, bool* read_ok) {
  std::ifstream ifs(path.c_str(), std::ios::in);
  if (!ifs.is_open()) {
    if (read_ok != nullptr) {
      *read_ok = false;
    }
    return 0;
  }
  int value = static_cast<char>(ifs.get()) - '0';
  if (read_ok != nullptr) {
    *read_ok = true;
  }
  return value;
}

class ControlNode {
 public:
  ControlNode(ros::NodeHandle& nh, ros::NodeHandle& pnh, int mode, int racing_num,
              const std::string& mode_source, bool enable_file_mode_fallback,
              bool file_mode_fallback_used, const std::string& mode_file_path,
              int mode_file_read_error_count)
      : nh_(nh),
        pnh_(pnh),
        mode_(mode),
        racing_num_(racing_num),
        mode_source_(mode_source),
        enable_file_mode_fallback_(enable_file_mode_fallback),
        file_mode_fallback_used_(file_mode_fallback_used),
        mode_file_path_(mode_file_path),
        mode_file_read_error_count_(mode_file_read_error_count) {
    nh_.param("/use_sim_time", simulation_, false);
    pnh_.param("enable_external_stop_file", enable_external_stop_file_, false);
    pnh_.param<std::string>("external_stop_file_path", external_stop_file_path_,
                            DefaultCommandPath());
    pnh_.param<std::string>("cmd_topic", cmd_topic_, autodrive_msgs::topic_contract::kVehicleCmd);
    pnh_.param<std::string>("carstate_topic", carstate_topic_,
                            autodrive_msgs::topic_contract::kCarState);
    pnh_.param<std::string>("approaching_goal_topic", approaching_goal_topic_,
                            autodrive_msgs::topic_contract::kApproachingGoal);
    // Planning input watchdog: use wall-time to avoid /clock validity/jumps during sim replay
    // startup. Default is stricter on real vehicle, looser in simulation replay.
    pnh_.param("input_timeout_sec", input_timeout_sec_, simulation_ ? 10.0 : 2.0);
    if (input_timeout_sec_ <= 0.0)
      input_timeout_sec_ = simulation_ ? 10.0 : 2.0;
    pnh_.param("pose_timeout_sec", pose_timeout_sec_, simulation_ ? 5.0 : 0.5);
    if (pose_timeout_sec_ <= 0.0)
      pose_timeout_sec_ = simulation_ ? 5.0 : 0.5;
    pnh_.param("diagnostics_rate_hz", diagnostics_rate_hz_, 1.0);
    {
      std::string diag_topic, global_diag_topic;
      bool pub_global = true;
      pnh_.param<std::string>("diagnostics_topic", diag_topic,
                              std::string(autodrive_msgs::topic_contract::kControlDiagnostics));
      pnh_.param("publish_global_diagnostics", pub_global, true);
      pnh_.param<std::string>("global_diagnostics_topic", global_diag_topic,
                              std::string(autodrive_msgs::topic_contract::kDiagnosticsGlobal));
      autodrive_msgs::DiagnosticsHelper::Config dcfg;
      dcfg.local_topic = diag_topic;
      dcfg.global_topic = global_diag_topic;
      dcfg.publish_global = pub_global;
      dcfg.rate_hz = diagnostics_rate_hz_;
      diag_helper_.Init(nh_, dcfg);
    }
    if (diagnostics_rate_hz_ <= 0.0) {
      diagnostics_rate_hz_ = 1.0;
    }

    if (enable_file_mode_fallback_ || enable_external_stop_file_) {
      ROS_WARN(
          "[control][deprecated][target-removal:2026-09-30] File-based compatibility path is "
          "enabled.");
    }

    external_stop_source_ = (simulation_ || !enable_external_stop_file_) ? "disabled" : "file";

    InitController();
    LoadParams();
    SetupSubscribers();

    pub_cmd_ = nh_.advertise<autodrive_msgs::HUAT_VehicleCmd>(cmd_topic_, 1000);
    ROS_INFO("[control] Command topic: %s", cmd_topic_.c_str());

    PublishDiagnostics(true);
  }

  // B19: Stop priority (highest first):
  //   P0: External stop file (operator-triggered, checked first)
  //   P1: Input timeout (planning layer crash detection, 500ms)
  //   P2: Controller stop_requested (mission complete / planner stop)
  // EBS hardware stop is outside software control (handled by vehicle_interface)
  void SpinOnce() {
    // H6 & Issue #10: Continuously maintain valid stop command when stopped, don't silently die
    if (stopped_) {
      uint8_t st = (stop_state_ == control_core::ControlStopState::MISSION_COMPLETE) ? 3 : 5;
      PublishCommand(BuildStopCommand(st, 80));
      PublishDiagnostics(true);
      return;
    }

    PublishDiagnostics(false);

    // P0: External stop file
    if (!simulation_ && enable_external_stop_file_ && CheckExternalStop()) {
      stop_state_ = control_core::ControlStopState::EXTERNAL_STOP_FILE;
      PublishEmergencyStop();
      ++external_stop_trigger_count_;
      PublishDiagnostics(true);
      stopped_ = true;
      return;
    }

    // Issue #11: CarState input timeout watchdog
    if (mode_ != fsd_common::ControlMode::kTest && mode_ != fsd_common::ControlMode::kEbs) {
      if (has_carstate_) {
        const double pose_age_sec = (ros::WallTime::now() - last_carstate_wall_time_).toSec();
        if (pose_age_sec > pose_timeout_sec_) {
          stop_state_ = control_core::ControlStopState::CARSTATE_TIMEOUT;
          ROS_ERROR(
              "[control] CarState input timeout: %.3f sec (threshold: %.3f sec). "
              "Localization/INS may have crashed. Triggering emergency stop.",
              pose_age_sec, pose_timeout_sec_);
          PublishEmergencyStop();
          pose_ready_ = false;
          PublishDiagnostics(true);
          stopped_ = true;
          return;
        }
      }
    }

    // P1 & Issue #9: PathLimits input timeout
    if (mode_ != fsd_common::ControlMode::kTest && mode_ != fsd_common::ControlMode::kEbs) {
      if (has_pathlimits_) {
        const double timeout_sec = (ros::WallTime::now() - last_pathlimits_wall_time_).toSec();
        if (timeout_sec > input_timeout_sec_) {
          stop_state_ = control_core::ControlStopState::INPUT_TIMEOUT;
          ROS_ERROR(
              "[control] PathLimits input timeout: %.3f sec (threshold: %.3f sec). "
              "Planning layer may have crashed. Triggering emergency stop.",
              timeout_sec, input_timeout_sec_);
          PublishEmergencyStop();
          ++input_timeout_count_;
          path_ready_ = false;
          PublishDiagnostics(true);
          stopped_ = true;
          return;
        }
      }
    }

    if (!path_ready_ &&
        !(mode_ == fsd_common::ControlMode::kTest || mode_ == fsd_common::ControlMode::kEbs)) {
      ROS_WARN_THROTTLE(1.0, "得不到有效的惯导路径信息");
      // Issue #9: If vehicle was running and path is lost, do not coast silently
      if (has_pathlimits_) {
        PublishEmergencyStop();
      }
      return;
    }

    if (controller_) {
      auto output = controller_->ComputeOutput();
      // P2 & Issue #10: Controller stop request (mission complete)
      if (output.stop_requested) {
        stop_state_ = control_core::ControlStopState::MISSION_COMPLETE;
        PublishCommand(BuildStopCommand(3, 80));
        PublishDiagnostics(true);
        stopped_ = true;
        return;
      }

      autodrive_msgs::HUAT_VehicleCmd cmd;
      cmd.head1 = 0XAA;
      cmd.head2 = 0X55;
      cmd.length = 10;

      // Issue #6: Clamp output values to protocol ranges to prevent uint8 overflow
      cmd.steering = static_cast<uint8_t>(std::clamp(output.steering, 0, 220));
      cmd.pedal_ratio = static_cast<uint8_t>(std::clamp(output.pedal_ratio, 0, 100));
      cmd.brake_force = static_cast<uint8_t>(std::clamp(output.brake_force, 0, 100));
      cmd.gear_position = 1;

      cmd.working_mode = (mode_ == fsd_common::ControlMode::kEbs) ? 2 : 1;
      cmd.racing_num = racing_num_;
      cmd.racing_status = output.racing_status;

      // H7: Steering rate limiting between consecutive commands
      if (steering_delta_max_ > 0.0 && steering_ratio_ > 0.0) {
        int max_delta = static_cast<int>(steering_delta_max_ * 180.0 / M_PI * steering_ratio_);
        if (max_delta < 1) {
          max_delta = 1;
        }
        int clamped = std::max(last_steering_ - max_delta, std::min(static_cast<int>(cmd.steering),
                                                                    last_steering_ + max_delta));
        clamped = std::max(0, std::min(255, clamped));
        cmd.steering = static_cast<uint8_t>(clamped);
      }

      // Compute checksum with overflow protection (8-bit wraparound)
      int checksum = cmd.head1 + cmd.head2 + cmd.length + cmd.steering + cmd.pedal_ratio +
                     cmd.brake_force + cmd.gear_position + cmd.working_mode + cmd.racing_num +
                     cmd.racing_status;
      cmd.checksum = static_cast<uint8_t>(checksum & 0xFF);  // Keep only low 8 bits

      // B28: Track last output for diagnostics
      last_steering_ = cmd.steering;
      last_pedal_ = cmd.pedal_ratio;
      last_brake_ = cmd.brake_force;

      PublishCommand(cmd);
      controller_->Tick();
    }
  }

 private:
  void InitController() {
    if (mode_ == fsd_common::ControlMode::kTest)
      controller_ = std::make_unique<control_core::TestController>();
    else if (mode_ == fsd_common::ControlMode::kLine)
      controller_ = std::make_unique<control_core::LineController>();
    else if (mode_ == fsd_common::ControlMode::kSkidpad)
      controller_ = std::make_unique<control_core::SkipController>();
    else if (mode_ == fsd_common::ControlMode::kEbs)
      controller_ = std::make_unique<control_core::EbsController>();
    else
      controller_ = std::make_unique<control_core::HighController>();
  }

  void LoadParams() {
    control_core::ControlParams params;
    std::string ns = (mode_ == fsd_common::ControlMode::kSkidpad) ? "st" : "pp";

    nh_.param(ns + "/angle_kp", params.angle_kp, 1.0);
    nh_.param(ns + "/angle_ki", params.angle_ki, 0.0);
    nh_.param(ns + "/angle_kd", params.angle_kd, 0.0);
    nh_.param(ns + "/steering_delta_max", params.steering_delta_max, 0.5);
    nh_.param(ns + "/angle_kv", params.angle_kv, 0.0);
    nh_.param(ns + "/angle_kl", params.angle_kl, 2.0);
    nh_.param("car_arg/length", params.car_length, 1.55);

    // FSSIM风格参数
    nh_.param("car_arg/cg_to_front", params.cg_to_front, 0.77);
    nh_.param("car_arg/cg_to_rear", params.cg_to_rear, 0.78);
    nh_.param("car_arg/mass", params.mass, 190.0);
    nh_.param(ns + "/enable_slip_compensation", params.enable_slip_compensation, true);
    nh_.param(ns + "/slip_gain", params.slip_gain, 0.5);
    nh_.param(ns + "/min_lookahead", params.min_lookahead, 2.0);
    nh_.param(ns + "/max_lookahead", params.max_lookahead, 10.0);
    nh_.param(ns + "/curvature_ff_gain", params.curvature_ff_gain, 1.0);
    nh_.param("braking/brake_kp", params.brake_kp, 40.0);
    nh_.param("braking/brake_max", params.brake_max, 80.0);
    nh_.param("braking/brake_speed_margin", params.brake_speed_margin, 0.5);

    if (controller_) {
      controller_->SetParams(params);
    }

    // H7: Cache steering rate-limiting params for output clamping in SpinOnce
    steering_delta_max_ = params.steering_delta_max;
    steering_ratio_ = params.steering_ratio;
  }

  void SetupSubscribers() {
    sub_pose_ = nh_.subscribe(carstate_topic_, 10, &ControlNode::PoseCallback, this);
    sub_last_ = nh_.subscribe(approaching_goal_topic_, 100, &ControlNode::LastCallback, this);

    ROS_INFO("[control] Subscribed car state topic: %s", carstate_topic_.c_str());
    ROS_INFO("[control] Subscribed approaching-goal topic: %s", approaching_goal_topic_.c_str());

    if (mode_ != fsd_common::ControlMode::kTest && mode_ != fsd_common::ControlMode::kEbs) {
      std::string pathlimits_topic;
      pnh_.param<std::string>("pathlimits_topic", pathlimits_topic,
                              autodrive_msgs::topic_contract::kPathLimits);
      sub_pathlimits_ =
          nh_.subscribe(pathlimits_topic, 100, &ControlNode::PathLimitsCallback, this);
      ROS_INFO("[control] Subscribed to pathlimits: %s", pathlimits_topic.c_str());

      // V2 PathLimits support
      pnh_.param<std::string>("pathlimits_v2_topic", pathlimits_v2_topic_,
                              "planning/pathlimits_v2");
      pnh_.param("compat/enable_pathlimits_v2_subscribe", enable_pathlimits_v2_subscribe_, false);
      pnh_.param("compat/enable_pathlimits_v2_auto_fallback", enable_pathlimits_v2_auto_fallback_,
                 true);
      pnh_.param("compat/pathlimits_source_stale_timeout_sec", pathlimits_source_stale_timeout_sec_,
                 -1.0);

      if (enable_pathlimits_v2_subscribe_) {
        sub_pathlimits_v2_ =
            nh_.subscribe(pathlimits_v2_topic_, 100, &ControlNode::PathLimitsV2Callback, this);
        ROS_INFO("[control] Subscribed to pathlimits_v2: %s (auto_fallback=%s)",
                 pathlimits_v2_topic_.c_str(),
                 enable_pathlimits_v2_auto_fallback_ ? "true" : "false");
      }
    }
  }

  void PathLimitsV2Callback(const autodrive_msgs::HUAT_PathLimitsV2::ConstPtr& msgs) {
    // V2 PathLimits callback - convert to V1 format and process (v1-fallback)
    if (!pose_ready_) {
      return;
    }

    // Convert V2 to V1 path format
    autodrive_msgs::HUAT_PathLimits v1_msgs;
    v1_msgs.header = msgs->header;
    v1_msgs.stamp = msgs->stamp;

    for (const auto& pt : msgs->path) {
      geometry_msgs::Point p;
      p.x = pt.x;
      p.y = pt.y;
      p.z = 0.0;
      v1_msgs.path.push_back(p);
    }

    v1_msgs.target_speeds = msgs->target_speeds;
    v1_msgs.curvatures = msgs->curvatures;

    // Process as V1
    auto v1_ptr = boost::make_shared<autodrive_msgs::HUAT_PathLimits>(v1_msgs);
    PathLimitsCallback(v1_ptr);
    active_pathlimits_source_ = "v2";
  }

  void PoseCallback(const autodrive_msgs::HUAT_CarState::ConstPtr& msgs) {
    // H3: NaN/Inf guards on incoming CarState before passing to controller
    if (!std::isfinite(msgs->car_state.x) || !std::isfinite(msgs->car_state.y) ||
        !std::isfinite(msgs->car_state.theta) || !std::isfinite(msgs->V) ||
        !std::isfinite(msgs->Vy) || !std::isfinite(msgs->Wz)) {
      ROS_WARN_THROTTLE(1.0, "[control] Rejected non-finite CarState update");
      return;
    }

    control_core::CarState state;
    state.x = msgs->car_state.x;
    state.y = msgs->car_state.y;
    state.theta = msgs->car_state.theta;
    state.v = msgs->V;

    // FSSIM风格扩展状态 - 从IMU获取
    state.vy = msgs->Vy;        // 横向速度
    state.yaw_rate = msgs->Wz;  // 偏航角速度
    state.ax = msgs->Ax;        // 纵向加速度
    state.ay = msgs->Ay;        // 横向加速度

    // Issue #11: Check header stamp age if valid
    if (msgs->header.stamp.isValid() && !msgs->header.stamp.isZero()) {
      const ros::Time now = ros::Time::now();
      if (now > msgs->header.stamp) {
        double age = (now - msgs->header.stamp).toSec();
        if (age > pose_timeout_sec_) {
          ROS_WARN_THROTTLE(1.0,
                            "[control] Stale CarState header stamp age: %.3fs (threshold: %.3fs)",
                            age, pose_timeout_sec_);
          return;
        }
      }
    }

    if (controller_) {
      controller_->UpdateCarState(state);
    }
    pose_ready_ = true;
    has_carstate_ = true;
    last_carstate_wall_time_ = ros::WallTime::now();
  }

  void PathLimitsCallback(const autodrive_msgs::HUAT_PathLimits::ConstPtr& msgs) {
    // M5: Do not reset pose_ready_ here; use a separate path_ready_ flag instead.
    // pose_ready_ should only reflect whether we have ever received a valid CarState.
    if (!pose_ready_) {
      return;
    }

    // B1: Validate PathLimits array length invariant
    // CRITICAL: path, target_speeds, curvatures must have same length
    const size_t path_len = msgs->path.size();
    const size_t speeds_len = msgs->target_speeds.size();
    const size_t curvatures_len = msgs->curvatures.size();

    if (path_len != speeds_len || path_len != curvatures_len) {
      ROS_ERROR(
          "[control] PathLimits array length mismatch: path=%zu, target_speeds=%zu, "
          "curvatures=%zu. "
          "Rejecting invalid path to prevent array out-of-bounds access.",
          path_len, speeds_len, curvatures_len);
      ++pathlimits_validation_error_count_;
      path_ready_ = false;
      PublishDiagnostics(true);
      return;
    }

    // B1 & Issue #8 & #9: Reject paths with fewer than 2 points; do NOT update watchdog
    if (path_len < 2) {
      ROS_WARN_THROTTLE(1.0,
                        "[control] Received path with %zu points (minimum 2 required), rejecting.",
                        path_len);
      path_ready_ = false;
      PublishDiagnostics(true);
      return;
    }

    std::vector<control_core::Position> path;
    path.reserve(msgs->path.size());
    for (const auto& path_tem : msgs->path) {
      control_core::Position pt;
      pt.x = path_tem.x;
      pt.y = path_tem.y;
      path.push_back(pt);
    }

    if (controller_) {
      controller_->UpdatePath(path);
      // P0-1: Pass per-point target speeds from planning to controller
      std::vector<double> speeds(msgs->target_speeds.begin(), msgs->target_speeds.end());
      controller_->UpdateTargetSpeeds(speeds);
      has_target_speeds_ = !speeds.empty();
      // Pass per-point curvatures for steering feedforward
      std::vector<double> curvatures(msgs->curvatures.begin(), msgs->curvatures.end());
      controller_->UpdateCurvatures(curvatures);
    }
    path_ready_ = true;
    has_pathlimits_ = true;
    last_pathlimits_wall_time_ = ros::WallTime::now();

    // B13: End-to-end latency tracking
    if (msgs->header.stamp.isValid() && !msgs->header.stamp.isZero()) {
      const ros::Time now = ros::Time::now();
      const double e2e = (now - msgs->header.stamp).toSec();
      if (e2e >= 0.0 && e2e < 10.0)  // sanity: ignore negative or huge values
      {
        e2e_latency_sum_ += e2e;
        if (e2e > e2e_latency_max_)
          e2e_latency_max_ = e2e;
        ++latency_sample_count_;
        const double warn_threshold = simulation_ ? 0.5 : kE2eLatencyWarnSec;
        if (e2e > warn_threshold) {
          ++e2e_latency_warn_count_;
          ROS_WARN_THROTTLE(2.0, "[control] E2E latency %.1fms exceeds threshold %.0fms",
                            e2e * 1000.0, warn_threshold * 1000.0);
        }
      }
      // Planning-to-control segment
      if (msgs->stamp.isValid() && !msgs->stamp.isZero()) {
        const double p2c = (now - msgs->stamp).toSec();
        if (p2c >= 0.0 && p2c < 10.0) {
          planning_latency_sum_ += p2c;
          if (p2c > planning_latency_max_)
            planning_latency_max_ = p2c;
        }
      }
    }
  }

  void LastCallback(const std_msgs::Bool::ConstPtr& msg) {
    finish_signal_ = msg->data;
    if (controller_) {
      controller_->SetFinishSignal(finish_signal_);
    }
  }

  bool CheckExternalStop() {
    std::ifstream ifs(external_stop_file_path_.c_str(), std::ios::in);
    if (!ifs.is_open()) {
      ++external_stop_file_open_error_count_;
      ROS_WARN_THROTTLE(1, "文件打开失败 (External Stop Check Failed to Open File)");
      return false;  // Don't stop on read error, just warn
    }
    // M6: Read entire file content, trim whitespace, and parse as integer
    std::string content;
    std::getline(ifs, content);
    // Trim leading/trailing whitespace
    size_t start = content.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) {
      return false;  // Empty file -> treat as no-stop (same as unreadable)
    }
    size_t end = content.find_last_not_of(" \t\r\n");
    std::string trimmed = content.substr(start, end - start + 1);
    int value = 0;
    try {
      value = std::stoi(trimmed);
    } catch (const std::exception&) {
      return false;  // Unparseable -> treat as stop
    }
    return value == 0;
  }

  autodrive_msgs::HUAT_VehicleCmd BuildStopCommand(uint8_t racing_status = 5,
                                                   uint8_t brake_force = 80) {
    autodrive_msgs::HUAT_VehicleCmd cmd;
    cmd.head1 = 0XAA;
    cmd.head2 = 0X55;
    cmd.length = 10;
    cmd.steering = 110;
    cmd.pedal_ratio = 0;
    cmd.brake_force = brake_force;
    cmd.gear_position = 0;
    cmd.working_mode = 1;
    cmd.racing_num = racing_num_;
    cmd.racing_status = racing_status;
    int checksum = cmd.head1 + cmd.head2 + cmd.length + cmd.steering + cmd.pedal_ratio +
                   cmd.brake_force + cmd.gear_position + cmd.working_mode + cmd.racing_num +
                   cmd.racing_status;
    cmd.checksum = static_cast<uint8_t>(checksum & 0xFF);
    return cmd;
  }

  void PublishEmergencyStop() { PublishCommand(BuildStopCommand(5, 80)); }

  void PublishCommand(const autodrive_msgs::HUAT_VehicleCmd& cmd) { pub_cmd_.publish(cmd); }

  void PublishDiagnostics(bool force) {
    using DH = autodrive_msgs::DiagnosticsHelper;

    uint8_t level = diagnostic_msgs::DiagnosticStatus::OK;
    std::string message = "OK";

    // B4: Check for input timeout
    if (input_timeout_count_ > 0) {
      level = diagnostic_msgs::DiagnosticStatus::ERROR;
      message = "INPUT_TIMEOUT";
    }

    // B1: Check for PathLimits validation errors
    if (pathlimits_validation_error_count_ > 0) {
      level = diagnostic_msgs::DiagnosticStatus::ERROR;
      message = "PATHLIMITS_VALIDATION_ERROR";
    }

    if (mode_source_ != "param") {
      level = diagnostic_msgs::DiagnosticStatus::WARN;
      message = "COMPAT_MODE_SOURCE";
    }
    if (mode_file_read_error_count_ > 0 || external_stop_file_open_error_count_ > 0) {
      level = diagnostic_msgs::DiagnosticStatus::WARN;
      message = "FILE_IO_WARN";
    }
    if (mode_source_ != "param" && !enable_file_mode_fallback_) {
      level = diagnostic_msgs::DiagnosticStatus::ERROR;
      message = "INVALID_MODE_SOURCE";
    }

    std::vector<diagnostic_msgs::KeyValue> kvs;
    kvs.push_back(DH::KV("mode_source", mode_source_));
    kvs.push_back(DH::KV("mode", std::to_string(mode_)));
    kvs.push_back(
        DH::KV("enable_file_mode_fallback", enable_file_mode_fallback_ ? "true" : "false"));
    kvs.push_back(DH::KV("file_mode_fallback_used", file_mode_fallback_used_ ? "true" : "false"));
    kvs.push_back(DH::KV("mode_file_path", mode_file_path_));
    kvs.push_back(
        DH::KV("mode_file_read_error_count", std::to_string(mode_file_read_error_count_)));
    kvs.push_back(DH::KV("external_stop_source", external_stop_source_));
    kvs.push_back(DH::KV("external_stop_file_open_error_count",
                         std::to_string(external_stop_file_open_error_count_)));
    kvs.push_back(
        DH::KV("external_stop_trigger_count", std::to_string(external_stop_trigger_count_)));

    // B1: Add PathLimits validation error count
    kvs.push_back(DH::KV("pathlimits_validation_error_count",
                         std::to_string(pathlimits_validation_error_count_)));

    // B4: Add input timeout count
    kvs.push_back(DH::KV("input_timeout_count", std::to_string(input_timeout_count_)));

    // B13: End-to-end latency metrics
    {
      const double e2e_mean =
          latency_sample_count_ > 0 ? (e2e_latency_sum_ / latency_sample_count_) * 1000.0 : 0.0;
      const double p2c_mean = latency_sample_count_ > 0
                                  ? (planning_latency_sum_ / latency_sample_count_) * 1000.0
                                  : 0.0;
      kvs.push_back(DH::KV("e2e_latency_mean_ms", std::to_string(e2e_mean)));
      kvs.push_back(DH::KV("e2e_latency_max_ms", std::to_string(e2e_latency_max_ * 1000.0)));
      kvs.push_back(DH::KV("planning_to_control_mean_ms", std::to_string(p2c_mean)));
      kvs.push_back(
          DH::KV("planning_to_control_max_ms", std::to_string(planning_latency_max_ * 1000.0)));
      kvs.push_back(DH::KV("e2e_latency_warn_count", std::to_string(e2e_latency_warn_count_)));
      kvs.push_back(DH::KV("latency_samples", std::to_string(latency_sample_count_)));
    }

    kvs.push_back(
        DH::KV("enable_external_stop_file", enable_external_stop_file_ ? "true" : "false"));
    kvs.push_back(DH::KV("external_stop_file_path", external_stop_file_path_));
    kvs.push_back(DH::KV("simulation", simulation_ ? "true" : "false"));
    kvs.push_back(DH::KV("stop_reason", control_core::ControlStopStateName(stop_state_)));
    kvs.push_back(DH::KV("cmd_topic", cmd_topic_));
    kvs.push_back(DH::KV("carstate_topic", carstate_topic_));
    kvs.push_back(DH::KV("approaching_goal_topic", approaching_goal_topic_));

    // B28: Longitudinal control diagnostics
    kvs.push_back(DH::KV("last_steering", std::to_string(last_steering_)));
    kvs.push_back(DH::KV("last_pedal", std::to_string(last_pedal_)));
    kvs.push_back(DH::KV("last_brake", std::to_string(last_brake_)));
    kvs.push_back(DH::KV("has_target_speeds", has_target_speeds_ ? "true" : "false"));

    diag_helper_.PublishStatus("control_entry_health", "control_ros/control_node", level, message,
                               kvs, ros::Time(0), force);
  }

 private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber sub_pathlimits_;
  ros::Subscriber sub_pathlimits_v2_;
  ros::Subscriber sub_pose_;
  ros::Subscriber sub_last_;
  ros::Publisher pub_cmd_;
  autodrive_msgs::DiagnosticsHelper diag_helper_;

  std::unique_ptr<control_core::ControllerBase> controller_;

  int mode_{0};
  int racing_num_{0};
  bool path_ready_{false};
  bool pose_ready_{false};
  bool finish_signal_{false};
  bool simulation_{false};
  std::string carstate_topic_{autodrive_msgs::topic_contract::kCarState};
  std::string approaching_goal_topic_{autodrive_msgs::topic_contract::kApproachingGoal};
  std::string cmd_topic_{autodrive_msgs::topic_contract::kVehicleCmd};

  std::string mode_source_{"none"};
  bool enable_file_mode_fallback_{false};
  bool file_mode_fallback_used_{false};
  std::string mode_file_path_{DefaultCommandPath()};
  int mode_file_read_error_count_{0};

  bool enable_external_stop_file_{false};
  std::string external_stop_file_path_{DefaultCommandPath()};
  std::string external_stop_source_{"disabled"};
  int external_stop_file_open_error_count_{0};
  int external_stop_trigger_count_{0};

  double diagnostics_rate_hz_{1.0};

  // B1: PathLimits validation error counter
  int pathlimits_validation_error_count_{0};

  // B4: Input timeout tracking
  double input_timeout_sec_{0.5};
  bool has_pathlimits_{false};
  ros::WallTime last_pathlimits_wall_time_;
  int input_timeout_count_{0};

  // Issue #11: CarState watchdog tracking
  double pose_timeout_sec_{0.5};
  bool has_carstate_{false};
  ros::WallTime last_carstate_wall_time_;

  // V2 PathLimits support
  std::string pathlimits_v2_topic_{"planning/pathlimits_v2"};
  bool enable_pathlimits_v2_subscribe_{false};
  bool enable_pathlimits_v2_auto_fallback_{true};
  double pathlimits_source_stale_timeout_sec_{-1.0};
  std::string active_pathlimits_source_{"v1"};

  // B13: End-to-end latency tracking (LiDAR → control command)
  double e2e_latency_sum_{0.0};
  double e2e_latency_max_{0.0};
  double planning_latency_sum_{0.0};
  double planning_latency_max_{0.0};
  int latency_sample_count_{0};
  int e2e_latency_warn_count_{0};
  static constexpr double kE2eLatencyWarnSec = 0.1;  // 100ms

  // B19/B30: Stop reason tracking
  control_core::ControlStopState stop_state_{control_core::ControlStopState::RUNNING};

  // H6: Graceful stop state — continue spinning to propagate diagnostics
  bool stopped_{false};
  int stop_spin_count_{0};
  static constexpr int kStopSpinIterations = 5;  // 5 spins at 10Hz = 0.5s

  // H7: Steering rate limiting parameters (loaded from controller params)
  double steering_delta_max_{0.5};
  double steering_ratio_{3.73};

  // B28: Last control output for diagnostics
  int last_steering_{110};
  int last_pedal_{0};
  int last_brake_{0};
  double last_target_speed_{0.0};
  bool has_target_speeds_{false};
};

}  // namespace control_ros

int main(int argc, char* argv[]) {
  setlocale(LC_ALL, "");

  ros::init(argc, argv, "control_new");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  int mode = 0;
  int racing_num = 0;
  std::string mode_source = "none";
  bool enable_file_mode_fallback = false;
  bool file_mode_fallback_used = false;
  std::string mode_file_path = control_ros::DefaultCommandPath();
  int mode_file_read_error_count = 0;

  private_nh.param("enable_file_mode_fallback", enable_file_mode_fallback, false);
  private_nh.param<std::string>("mode_file_path", mode_file_path,
                                control_ros::DefaultCommandPath());

  if (private_nh.getParam("mode", mode)) {
    ROS_INFO("Loaded mode from param: %d", mode);
    mode_source = "param";
  } else if (enable_file_mode_fallback) {
    file_mode_fallback_used = true;
    bool read_ok = false;
    mode = control_ros::ReadModeFromFile(mode_file_path, &read_ok);
    if (!read_ok) {
      ++mode_file_read_error_count;
      ROS_ERROR("Failed to read mode from file: %s", mode_file_path.c_str());
    }
    mode_source = read_ok ? "file" : "none";
    ROS_WARN("Loaded mode from file fallback: %d", mode);
  } else {
    ROS_ERROR("Mode is missing and file fallback is disabled. Please set private param '~mode'.");
    return 1;
  }

  if (mode == 0) {
    ROS_ERROR("Control mode is 0 (invalid for runtime). mode_source=%s", mode_source.c_str());
    return 1;
  }

  // Load racing_num from param (defaults to 0 if not set)
  private_nh.param("racing_num", racing_num, 0);
  if (racing_num > 0) {
    ROS_INFO("Loaded racing_num from param: %d", racing_num);
  }

  control_ros::ControlNode node(nh, private_nh, mode, racing_num, mode_source,
                                enable_file_mode_fallback, file_mode_fallback_used, mode_file_path,
                                mode_file_read_error_count);

  ros::Rate rate(10);
  ros::Duration(1).sleep();
  while (ros::ok()) {
    ros::spinOnce();
    node.SpinOnce();
    rate.sleep();
  }

  return 0;
}
