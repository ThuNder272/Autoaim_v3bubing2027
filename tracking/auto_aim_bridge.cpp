#include "tracking/auto_aim_bridge.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <optional>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tools/math_tools.hpp"
#include "tracking/absolute_aim_reference.hpp"
#include "tracking/bridge_config.hpp"
#include "tracking/detection_adapter.hpp"
#include "tracking/polygon_utils.hpp"

namespace sf2
{
namespace tracking
{

AutoAimBridge::AutoAimBridge(
  const std::string & config_path, const std::string & enemy_color_override)
: flattened_config_path_(config::create_flattened_config(config_path, enemy_color_override))
{
  const auto root = YAML::LoadFile(config_path);
  auto tracking_frame = config::TrackingFrame::gimbal;
  if (root["serial"] && root["serial"]["protocol"]) {
    const auto migration_config = config::load_migration_config(root);
    protocol_ = migration_config.serial_protocol;
    tracking_frame = migration_config.tracking_frame;
    enable_velocity_feedforward_ = migration_config.enable_velocity_feedforward;
    enable_acceleration_feedforward_ = migration_config.enable_acceleration_feedforward;
  }
  const auto derivative_config = root["auto_aim"];
  const auto read_derivative = [&derivative_config](const char * key) {
    return derivative_config && derivative_config[key] ?
      derivative_config[key].as<double>() : 0.0;
  };
  derivative_filter_ = AngularDerivativeFilter({
    read_derivative("derivative_max_rate_rad_s"),
    read_derivative("derivative_max_acceleration_rad_s2"),
    read_derivative("derivative_filter_cutoff_hz")});
  use_detector_corners_ =
    root["pnp"] && root["pnp"]["use_detector_corners"]
      ? root["pnp"]["use_detector_corners"].as<bool>()
      : true;
  bbox_shrink_ =
    root["pnp"] && root["pnp"]["bbox_shrink"] ? root["pnp"]["bbox_shrink"].as<double>() : 1.0;
  aim_detection_delta_base_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "max_prediction_detection_delta_px", 140.0);
  aim_detection_delta_min_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "min_prediction_detection_delta_px", 120.0);
  aim_detection_delta_max_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "max_prediction_detection_cap_px", 220.0);
  aim_detection_delta_nominal_scale_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "prediction_detection_nominal_scale_px", 56.0);
  aim_max_jump_delta_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "max_prediction_jump_delta_px", 120.0);
  preview_max_jump_delta_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "preview_max_jump_delta_px", 220.0);
  preview_dt_s_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "preview_dt_ms", 160.0) / 1e3;
  preview_observed_gate_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "preview_observed_gate_px", 180.0);
  preview_smooth_guard_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "preview_smooth_guard_px", 80.0);
  preview_smooth_alpha_ =
    std::clamp(
      config::read_nested_double_prefer(root, "aim", "auto_aim", "preview_smooth_alpha", 0.35), 0.0,
      1.0);
  aim_stickiness_bonus_px_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "aim_stickiness_bonus_px", 50.0);
  preview_tracker_bonus_px_ = config::read_nested_double(root, "aim", "preview_tracker_bonus_px", 35.0);
  aim_tracker_bonus_px_ = config::read_nested_double(root, "aim", "aim_tracker_bonus_px", 60.0);
  aim_preview_consensus_bonus_px_ =
    config::read_nested_double(root, "aim", "aim_preview_consensus_bonus_px", 45.0);
  aim_pending_switch_penalty_px_ =
    config::read_nested_double(root, "aim", "aim_pending_switch_penalty_px", 60.0);
  aim_command_switch_cooldown_s_ = std::max(
    0.0, config::read_nested_double_prefer(root, "aim", "auto_aim", "aim_command_switch_cooldown_ms", 0.0) / 1e3);
  aim_pitch_offset_rad_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "pitch_offset_deg", 0.0) *
    CV_PI / 180.0;
  aim_yaw_offset_rad_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "yaw_offset_deg", 0.0) *
    CV_PI / 180.0;
  relative_position_yaw_control_ =
    root["serial"] && root["serial"]["yaw_control_mode"] &&
    root["serial"]["yaw_control_mode"].as<std::string>() == "relative_position";
  // 第 1 步参数(缺省关闭,行为与旧版一致)
  const auto read_bool_prefer = [&root](const char * key, bool def) -> bool {
    for (const char * section : {"aim", "auto_aim"}) {
      if (root[section] && root[section][key]) {
        try {
          return root[section][key].as<bool>();
        } catch (const YAML::Exception &) {
          return def;
        }
      }
    }
    return def;
  };
  pulse_modulation_enable_ = read_bool_prefer("pulse_modulation_enable", false);
  pulse_cmd_on_yaw_deg_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_cmd_on_yaw_deg", pulse_cmd_on_yaw_deg_);
  pulse_cmd_max_yaw_deg_ = std::max(
    pulse_cmd_on_yaw_deg_, config::read_nested_double_prefer(
      root, "aim", "auto_aim", "pulse_cmd_max_yaw_deg", pulse_cmd_max_yaw_deg_));
  pulse_yaw_proportional_gain_ = std::max(
    0.0, config::read_nested_double_prefer(
      root, "aim", "auto_aim", "pulse_yaw_proportional_gain",
      pulse_yaw_proportional_gain_));
  pulse_cmd_on_pitch_deg_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_cmd_on_pitch_deg", pulse_cmd_on_pitch_deg_);
  pulse_cmd_on_pitch_up_deg_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_cmd_on_pitch_up_deg", pulse_cmd_on_pitch_up_deg_);
  pulse_cmd_on_pitch_down_deg_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_cmd_on_pitch_down_deg", pulse_cmd_on_pitch_down_deg_);
  if (pulse_cmd_on_pitch_up_deg_ <= 0.0) {
    pulse_cmd_on_pitch_up_deg_ = pulse_cmd_on_pitch_deg_;
  }
  if (pulse_cmd_on_pitch_down_deg_ <= 0.0) {
    pulse_cmd_on_pitch_down_deg_ = pulse_cmd_on_pitch_deg_;
  }
  pulse_rate_on_yaw_dps_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_rate_on_yaw_dps", pulse_rate_on_yaw_dps_);
  pulse_rate_on_pitch_dps_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_rate_on_pitch_dps", pulse_rate_on_pitch_dps_);
  pulse_settle_band_yaw_deg_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_settle_band_yaw_deg", pulse_settle_band_yaw_deg_);
  pulse_settle_band_pitch_deg_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "pulse_settle_band_pitch_deg", pulse_settle_band_pitch_deg_);
  lead_enable_ = read_bool_prefer("lead_enable", true);
  lead_comm_exec_ms_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "lead_comm_exec_ms", lead_comm_exec_ms_);
  lead_include_fly_time_ = read_bool_prefer("lead_include_fly_time", true);
  // 停止滑行实测(step1_final2/step1_v3 trace 下降沿统计): 指令归零后云台
  // p50 再滑 80~90ms(1~2°)。持续旋转时提前这么久关断,把滑行距离算掉。
  stop_coast_ms_ = config::read_nested_double_prefer(root, "aim", "auto_aim", "stop_coast_ms", 90.0);
  stop_anticipation_scale_ = config::read_nested_double_prefer(
    root, "aim", "auto_aim", "stop_anticipation_scale", stop_anticipation_scale_);
  stop_anticipation_cap_deg_ = config::read_nested_double_prefer(
    root, "aim", "auto_aim", "stop_anticipation_cap_deg", stop_anticipation_cap_deg_);
  // pitch 命令形态:连续比例(默认,匹配 EC 增量位置伺服)/脉冲试验(回退)
  pitch_pulse_mode_ = read_bool_prefer("pitch_pulse_mode", true);
  pitch_continuous_gain_ = config::read_nested_double_prefer(
    root, "aim", "auto_aim", "pitch_continuous_gain", pitch_continuous_gain_);
  pitch_continuous_max_deg_ = std::max(
    std::max(pulse_cmd_on_pitch_up_deg_, pulse_cmd_on_pitch_down_deg_),
    config::read_nested_double_prefer(
      root, "aim", "auto_aim", "pitch_continuous_max_deg", pitch_continuous_max_deg_));
  lead_pixel_enable_ = read_bool_prefer("lead_pixel_enable", true);
  aim_reuse_timeout_s_ =
    config::read_nested_double_prefer(root, "aim", "auto_aim", "aim_reuse_timeout_s", 0.18);
  preview_reuse_timeout_s_ = std::max(
    aim_reuse_timeout_s_,
    config::read_nested_double_prefer(root, "aim", "auto_aim", "preview_reuse_timeout_s", 0.45));
  solver_ = std::make_unique<auto_aim::Solver>(flattened_config_path_);
  tracker_ = std::make_unique<auto_aim::Tracker>(flattened_config_path_, *solver_, tracking_frame);
  aimer_ = std::make_unique<auto_aim::Aimer>(flattened_config_path_);
}

AutoAimBridge::~AutoAimBridge()
{
  if (!flattened_config_path_.empty()) {
    std::error_code ec;
    std::filesystem::remove(flattened_config_path_, ec);
  }
}

void AutoAimBridge::set_gimbal_quaternion(const Eigen::Quaterniond & q)
{
  solver_->set_R_gimbal2world(q);
}

void AutoAimBridge::set_gimbal_rotation(const Eigen::Matrix3d & rotation)
{
  solver_->set_R_gimbal2world(rotation);
  const auto ypr = tools::eulers(rotation, 2, 1, 0);
  gimbal_yaw_deg_ = ypr[0] * 180.0 / CV_PI;
  gimbal_pitch_deg_ = ypr[1] * 180.0 / CV_PI;
  has_gimbal_pose_ = true;
}

void AutoAimBridge::set_gimbal_euler_deg(double yaw_deg, double pitch_deg)
{
  Eigen::Vector3d ypr {
    yaw_deg * CV_PI / 180.0,
    pitch_deg * CV_PI / 180.0,
    0.0};
  solver_->set_R_gimbal2world(tools::rotation_matrix(ypr));
  set_command_euler_deg(yaw_deg, pitch_deg);
}

void AutoAimBridge::set_command_euler_deg(double yaw_deg, double pitch_deg)
{
  gimbal_yaw_deg_ = yaw_deg;
  gimbal_pitch_deg_ = pitch_deg;
  has_gimbal_pose_ = true;
}

void AutoAimBridge::set_absolute_reference_context(
  std::uint16_t pose_epoch, std::uint32_t reference_time_ec_us, bool fire_request,
  bool time_sync_valid)
{
  if (protocol_ == config::SerialProtocol::absolute_inertial_v3 && pose_epoch_ != pose_epoch) {
    // No cross-epoch transform is available. Recreate all world-frame estimator
    // and candidate state before observations in the new basis are consumed.
    tracker_ = std::make_unique<auto_aim::Tracker>(
      flattened_config_path_, *solver_, auto_aim::TrackingFrame::aim_world);
    aimer_ = std::make_unique<auto_aim::Aimer>(flattened_config_path_);
    derivative_filter_.reset();
    has_prev_gimbal_pose_ = false;
    prev_gimbal_yaw_deg_ = 0.0;
    prev_gimbal_R_ = Eigen::Matrix3d::Identity();
    has_last_aim_ = false;
    last_aim_armor_id_ = -1;
    pending_aim_switch_armor_id_ = -1;
    pending_aim_switch_count_ = 0;
    last_aim_center_ = {};
    last_aim_polygon_.clear();
    last_aim_distance_m_ = last_aim_pitch_drop_rad_ = 0.0;
    last_aim_yaw_deg_ = last_aim_pitch_deg_ = 0.0;
    last_aim_timestamp_ = last_command_switch_timestamp_ = {};
    has_last_preview_ = false;
    last_preview_armor_id_ = -1;
    last_preview_center_ = {};
    last_preview_polygon_.clear();
    last_preview_distance_m_ = 0.0;
    last_preview_timestamp_ = {};
    has_prev_frame_timestamp_ = false;
    prev_frame_timestamp_ = {};
  }
  pose_epoch_ = pose_epoch;
  reference_time_ec_us_ = reference_time_ec_us;
  fire_request_ = fire_request;
  time_sync_valid_ = time_sync_valid;
  if (!time_sync_valid_) {
    derivative_filter_.reset();
  }
}

TrackResult AutoAimBridge::process_frame(
  const cv::Mat & frame, const std::vector<vision::Detection2D> & detections,
  std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool catch_up_to_wall_clock)
{
  TrackResult result;
  result.armors = adapt_detections(detections, frame.size(), use_detector_corners_, bbox_shrink_);
  const bool tracker_use_enemy_color = std::all_of(
    detections.begin(), detections.end(),
    [](const vision::Detection2D & detection) { return detection.color_id >= 0; });
  // 云台自运动补偿:把相邻两帧枪口姿态的相对旋转交给 EKF predict,
  // 否则云台扫视会把静止目标学成高速运动,状态跑飞、瞄准不收敛。
  // Δψ 超过 15°/帧(≈780°/s)只可能是模式切换回零甩动/编码器绕回/人为搬动,
  // 这种姿态跳变是假值,跳过本帧补偿以免毒化 EKF。
  constexpr double kMaxGimbalDpsiPerFrameDeg = 15.0;
  double gimbal_dpsi_rad = 0.0;
  Eigen::Matrix3d gimbal_dR = Eigen::Matrix3d::Identity();
  if (has_gimbal_pose_ && has_prev_gimbal_pose_) {
    const double dpsi_deg = gimbal_yaw_deg_ - prev_gimbal_yaw_deg_;
    if (std::abs(dpsi_deg) <= kMaxGimbalDpsiPerFrameDeg) {
      gimbal_dpsi_rad = tools::limit_rad(dpsi_deg * CV_PI / 180.0);
      gimbal_dR = solver_->R_gimbal2world().transpose() * prev_gimbal_R_;
    }
  }
  result.targets = tracker_->track(
    result.armors, timestamp, tracker_use_enemy_color, gimbal_dpsi_rad, gimbal_dR);
  result.tracker_state = tracker_->state();
  if (has_gimbal_pose_) {
    has_prev_gimbal_pose_ = true;
    prev_gimbal_yaw_deg_ = gimbal_yaw_deg_;
    prev_gimbal_R_ = solver_->R_gimbal2world();
  }

  // Populate aimer debug candidates, but only publish commands after all gates pass.
  aimer_->aim(result.targets, timestamp, bullet_speed, catch_up_to_wall_clock);

  result.legacy_command.has_target = false;
  result.legacy_command.fire = false;
  result.legacy_command.yaw_deg = 0.0;
  result.legacy_command.pitch_deg = 0.0;
  result.legacy_command.armor_x = frame.cols / 2;
  result.legacy_command.armor_y = frame.rows / 2;
  result.aim_source = "none";
  result.aim_block_reason = result.targets.empty() ? "no_target" : "no_candidates";
  result.preview_source = "none";
  result.preview_dt_ms = preview_dt_s_ * 1e3;

  const auto project_target = [&](const Eigen::Vector4d & xyza, const auto_aim::Target & target) {
    return protocol_ == config::SerialProtocol::absolute_inertial_v3 ?
      solver_->reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name) :
      solver_->reproject_armor_from_gimbal(xyza.head(3), xyza[3], target.armor_type, target.name);
  };

  for (const auto & target : result.targets) {
    for (const auto & xyza : target.armor_xyza_list()) {
      result.tracked_polygons.emplace_back(
        project_target(xyza, target));
    }
  }

  result.aim_valid = false;
  if (!result.targets.empty()) {
    const auto & target = result.targets.front();
    const auto tracker_info = tracker_->last_selection_info();
    const int tracker_confirmed_armor_id = target.last_id;
    result.tracker_confirmed_armor_id = tracker_confirmed_armor_id;
    result.tracker_selected_area_ratio = tracker_info.area_ratio;
    result.tracker_selected_score = tracker_info.score;
    result.tracker_keep_last_id = tracker_info.keep_last_id;
    result.selected_observation_available = tracker_info.selected_observation_available;
    result.selected_observation_armor_id = tracker_info.selected_observation_armor_id;
    result.selected_observation_pnp_valid = tracker_info.selected_observation_pnp_valid;
    result.selected_observation_pnp_error = tracker_info.selected_observation_pnp_error;
    result.selected_observation_used_bbox_fallback =
      tracker_info.selected_observation_used_bbox_fallback;
    result.pnp_source = tracker_info.selected_observation_available ? "selected_current" : "none";
    result.spin_mode = aimer_->debug_spin_mode;
    result.target_angular_speed_rad_s = target.ekf_x()[7];
    result.assoc_d2 = tracker_info.assoc_d2;
    result.assoc_gate_pass = tracker_info.assoc_gate_pass;
    result.n_updated_armors = tracker_info.n_updated_armors;
    const auto nis_it = target.ekf().data.find("nis");
    result.last_update_nis = nis_it != target.ekf().data.end() ? nis_it->second : 0.0;
    const auto fallback_center = choose_target_center(result.armors, result.targets, frame.size());
    const auto observed_scale_px = choose_target_scale_px(result.armors, result.targets);
    const bool can_reuse_last =
      has_last_aim_ && tools::delta_time(timestamp, last_aim_timestamp_) <= aim_reuse_timeout_s_;
    const bool can_reuse_preview =
      has_last_preview_ &&
      tools::delta_time(timestamp, last_preview_timestamp_) <= preview_reuse_timeout_s_;

    struct PreviewSelection
    {
      int armor_id = -1;
      std::vector<cv::Point2f> polygon;
      cv::Point center {};
      double distance = 0.0;
      double delta_fallback = 0.0;
      double delta_previous = 0.0;
      double score = 0.0;
    };

    std::optional<CandidateSelection> selected;
    std::optional<CandidateSelection> last_command_selected;
    std::optional<PreviewSelection> preview_selected;
    std::string reject_reason = "no_valid_candidate";
    int candidate_rank = 0;
    auto reset_pending_aim_switch = [&]() {
      pending_aim_switch_armor_id_ = -1;
      pending_aim_switch_count_ = 0;
    };
    auto mark_pending_aim_switch = [&](int armor_id) {
      if (pending_aim_switch_armor_id_ == armor_id) {
        ++pending_aim_switch_count_;
      } else {
        pending_aim_switch_armor_id_ = armor_id;
        pending_aim_switch_count_ = 1;
      }
    };

    {
      auto preview_target = target;
      preview_target.predict(
        timestamp + std::chrono::microseconds(static_cast<int>(std::lround(preview_dt_s_ * 1e6))));
      const auto preview_xyza_list = preview_target.armor_xyza_list();

      std::vector<PreviewSelection> preview_candidates;
      preview_candidates.reserve(preview_xyza_list.size());
      for (int armor_id = 0; armor_id < static_cast<int>(preview_xyza_list.size()); ++armor_id) {
        if (!result.spin_mode && armor_id != tracker_confirmed_armor_id) {
          continue;
        }
        const auto & xyza = preview_xyza_list[armor_id];
        auto polygon =
          project_target(xyza, target);
        const auto distance = xyza.head(3).norm();
        if (distance <= 0.0 || distance >= 10.0 || !polygon_is_reasonable(polygon, frame.size())) {
          continue;
        }

        const auto center = polygon_center(polygon);
        const auto delta_fallback = cv::norm(cv::Point2f(
          static_cast<float>(center.x - fallback_center.x),
          static_cast<float>(center.y - fallback_center.y)));
        const auto delta_previous =
          can_reuse_preview
            ? cv::norm(cv::Point2f(
                static_cast<float>(center.x - last_preview_center_.x),
                static_cast<float>(center.y - last_preview_center_.y)))
            : delta_fallback;
        preview_candidates.push_back(
          {armor_id, std::move(polygon), center, distance, delta_fallback, delta_previous});
      }

      if (!preview_candidates.empty()) {
        const int observed_armor_id = tracker_confirmed_armor_id;
        const double observed_bonus = preview_tracker_bonus_px_;
        std::optional<PreviewSelection> last_preview_candidate;
        std::optional<PreviewSelection> observed_preview_candidate;
        auto last_preview_score = std::numeric_limits<double>::infinity();

        auto best_score = std::numeric_limits<double>::infinity();
        for (auto candidate : preview_candidates) {
          double score = candidate.delta_fallback;
          if (can_reuse_preview) {
            score += candidate.delta_previous * 0.35;
            if (candidate.armor_id == last_preview_armor_id_) {
              score -= aim_stickiness_bonus_px_;
            }
          }
          if (candidate.armor_id == observed_armor_id) {
            score -= observed_bonus;
          }
          candidate.score = score;

          if (can_reuse_preview && candidate.armor_id == last_preview_armor_id_) {
            last_preview_candidate = candidate;
            last_preview_score = score;
          }
          if (candidate.armor_id == observed_armor_id) {
            observed_preview_candidate = candidate;
          }

          if (!preview_selected.has_value() || score < best_score) {
            preview_selected = candidate;
            best_score = score;
          }
        }

        if (
          observed_preview_candidate.has_value() &&
          observed_preview_candidate->delta_fallback <= preview_observed_gate_px_)
        {
          preview_selected = observed_preview_candidate;
          best_score = observed_preview_candidate->score;
        }

        if (
          can_reuse_preview && preview_selected.has_value() && last_preview_candidate.has_value() &&
          preview_selected->armor_id != last_preview_armor_id_)
        {
          const double switch_margin_px = aim_stickiness_bonus_px_;
          const double switch_jump_guard_px = std::min(preview_max_jump_delta_px_, 120.0);
          if (
            preview_selected->delta_previous > switch_jump_guard_px &&
            last_preview_score <= best_score + switch_margin_px)
          {
            preview_selected = last_preview_candidate;
          }
        }
      }
    }

    for (const auto & candidate : aimer_->debug_candidate_points) {
      ++candidate_rank;
      if (!candidate.valid) {
        if (reject_reason == "no_valid_candidate") {
          reject_reason = "candidate_invalid";
        }
        continue;
      }
      // 非小陀螺只能瞄当前实际观测板。候选评分和历史粘滞不能把已经过时的
      // 虚拟板重新选回来；提前切板只允许发生在确认的小陀螺状态。
      if (!result.spin_mode && candidate.armor_id != tracker_confirmed_armor_id) {
        reject_reason = "non_spin_observed_armor_gate";
        continue;
      }

      auto polygon = project_target(candidate.xyza, target);
      const auto distance = candidate.xyza.head(3).norm();
      if (distance <= 0.0 || distance >= 10.0 || !polygon_is_reasonable(polygon, frame.size())) {
        reject_reason = distance <= 0.0 || distance >= 10.0 ? "distance_gate" : "polygon_gate";
        continue;
      }

      const auto center = polygon_center(polygon);
      const auto delta_fallback = cv::norm(cv::Point2f(
        static_cast<float>(center.x - fallback_center.x),
        static_cast<float>(center.y - fallback_center.y)));
      const auto delta_previous =
        can_reuse_last
          ? cv::norm(cv::Point2f(
              static_cast<float>(center.x - last_aim_center_.x),
              static_cast<float>(center.y - last_aim_center_.y)))
          : delta_fallback;
      const bool same_control_armor =
        can_reuse_last && candidate.armor_id == last_aim_armor_id_;
      const bool same_tracker_armor = candidate.armor_id == tracker_confirmed_armor_id;
      const bool upstream_switched =
        can_reuse_last && tracker_confirmed_armor_id >= 0 &&
        tracker_confirmed_armor_id != last_aim_armor_id_;

      double score = delta_fallback + candidate_rank * 10.0;
      if (can_reuse_last) {
        score += delta_previous * 0.35;
        if (same_control_armor) {
          score -= aim_stickiness_bonus_px_;
        }
      }
      if (same_tracker_armor) {
        score -= aim_tracker_bonus_px_;
      }
      if (preview_selected.has_value() && candidate.armor_id == preview_selected->armor_id) {
        score -= aim_preview_consensus_bonus_px_;
      }
      if (upstream_switched && !same_tracker_armor) {
        score += aim_pending_switch_penalty_px_;
      }

      CandidateSelection current {
        &candidate, std::move(polygon), center, distance, delta_fallback, delta_previous, score,
        false};
      const auto detection_gate_px =
        adaptive_detection_gate_px(observed_scale_px, current.polygon, same_control_armor);
      if (delta_fallback > detection_gate_px) {
        reject_reason = "detection_delta_gate";
        continue;
      }
      if (
        can_reuse_last && !same_control_armor && delta_previous > aim_max_jump_delta_px_ &&
        !(upstream_switched && same_tracker_armor))
      {
        reject_reason = "jump_gate";
        continue;
      }

      if (!selected.has_value() || current.score < selected->score) {
        selected = current;
      }
      if (can_reuse_last && candidate.armor_id == last_aim_armor_id_) {
        if (!last_command_selected.has_value() || current.score < last_command_selected->score) {
          last_command_selected = current;
        }
      }
    }

    if (preview_selected.has_value()) {
      const bool same_preview_armor =
        can_reuse_preview && preview_selected->armor_id == last_preview_armor_id_;
      if (
        can_reuse_preview && !same_preview_armor &&
        preview_selected->delta_previous > preview_max_jump_delta_px_)
      {
        preview_selected.reset();
      }
    }

    const bool should_smooth_preview =
      preview_selected.has_value() && !selected.has_value() && can_reuse_preview &&
      preview_selected->delta_previous > preview_smooth_guard_px_;
    if (should_smooth_preview) {
      preview_selected->polygon = blend_polygon(
        last_preview_polygon_, preview_selected->polygon, preview_smooth_alpha_);
      preview_selected->center = polygon_center(preview_selected->polygon);
      preview_selected->distance =
        preview_smooth_alpha_ * preview_selected->distance +
        (1.0 - preview_smooth_alpha_) * last_preview_distance_m_;
      preview_selected->delta_previous = cv::norm(cv::Point2f(
        static_cast<float>(preview_selected->center.x - last_preview_center_.x),
        static_cast<float>(preview_selected->center.y - last_preview_center_.y)));
    }

    if (preview_selected.has_value()) {
      result.preview_available = true;
      result.preview_source = should_smooth_preview ? "smoothed" : "current";
      result.preview_polygon = preview_selected->polygon;
      result.preview_center = preview_selected->center;
      result.preview_distance_m = preview_selected->distance;
      result.preview_selected_armor_id = preview_selected->armor_id;
      result.preview_center_delta_px = preview_selected->delta_fallback;
      result.preview_reuse_age_ms = 0.0;
      has_last_preview_ = true;
      last_preview_armor_id_ = preview_selected->armor_id;
      last_preview_center_ = preview_selected->center;
      last_preview_polygon_ = result.preview_polygon;
      last_preview_distance_m_ = preview_selected->distance;
      last_preview_timestamp_ = timestamp;
    } else if (can_reuse_preview) {
      result.preview_available = true;
      result.preview_source = "reuse_last";
      result.preview_polygon = last_preview_polygon_;
      result.preview_center = last_preview_center_;
      result.preview_distance_m = last_preview_distance_m_;
      result.preview_selected_armor_id = last_preview_armor_id_;
      result.preview_center_delta_px = -1.0;
      result.preview_reuse_age_ms = tools::delta_time(timestamp, last_preview_timestamp_) * 1e3;
    }

    if (selected.has_value()) {
      const int selected_armor_id = selected->aim_point->armor_id;
      const bool switching_command_armor =
        can_reuse_last && selected_armor_id != last_aim_armor_id_;
      const bool upstream_switched =
        can_reuse_last && tracker_confirmed_armor_id >= 0 &&
        tracker_confirmed_armor_id != last_aim_armor_id_;
      const bool within_switch_cooldown =
        can_reuse_last &&
        last_command_switch_timestamp_ != std::chrono::steady_clock::time_point {} &&
        tools::delta_time(timestamp, last_command_switch_timestamp_) <= aim_command_switch_cooldown_s_;
      if (
        switching_command_armor && !upstream_switched && last_command_selected.has_value() &&
        preview_selected.has_value() && preview_selected->armor_id != selected_armor_id &&
        last_command_selected->score <= selected->score + aim_stickiness_bonus_px_)
      {
        selected = last_command_selected;
      }
      if (
        selected.has_value() && switching_command_armor && !upstream_switched &&
        within_switch_cooldown && last_command_selected.has_value() &&
        last_command_selected->score <= selected->score + aim_stickiness_bonus_px_ * 0.5)
      {
        selected = last_command_selected;
      }
    }

    if (selected.has_value()) {
      const int selected_armor_id = selected->aim_point->armor_id;
      const bool switching_command_armor =
        can_reuse_last && selected_armor_id != last_aim_armor_id_;
      const bool upstream_switched =
        can_reuse_last && tracker_confirmed_armor_id >= 0 &&
        tracker_confirmed_armor_id != last_aim_armor_id_;
      if (switching_command_armor) {
        const bool preview_prefers_last =
          preview_selected.has_value() && preview_selected->armor_id == last_aim_armor_id_;
        const bool preview_matches_new =
          preview_selected.has_value() && preview_selected->armor_id == selected_armor_id;
        mark_pending_aim_switch(selected_armor_id);
        const bool switch_confirmed =
          preview_matches_new || upstream_switched ||
          pending_aim_switch_count_ >= kAimSwitchConfirmFrames;
        if (
          (preview_prefers_last && selected->delta_previous > aim_max_jump_delta_px_) ||
          !switch_confirmed)
        {
          reject_reason = "jump_gate";
          selected.reset();
        } else {
          reset_pending_aim_switch();
        }
      } else {
        reset_pending_aim_switch();
      }
    } else {
      reset_pending_aim_switch();
    }

    if (selected.has_value()) {
      result.aim_polygon = std::move(selected->polygon);
      result.aim_distance_m = selected->distance;
      result.aim_pitch_drop_rad = selected->aim_point->pitch_drop_rad;
      result.aim_center = selected->center;
      result.aim_selected_armor_id = tracker_confirmed_armor_id;
      result.aim_command_armor_id = selected->aim_point->armor_id;
      result.aim_center_delta_px = selected->delta_fallback;
      result.legacy_command.armor_x = selected->center.x;
      result.legacy_command.armor_y = selected->center.y;
      if (!tracker_info.selected_observation_available) {
        result.legacy_command.has_target = false;
        result.aim_valid = false;
        result.aim_block_reason = "no_observation";
      } else if (!has_gimbal_pose_) {
        result.legacy_command.has_target = false;
        result.aim_valid = false;
        result.aim_block_reason = "no_gimbal_pose";
      } else {
        result.aim_valid = true;
        result.aim_source = "current";
        result.aim_block_reason = "ready";
        if (protocol_ == config::SerialProtocol::absolute_inertial_v3) {
          const auto * trajectory = aimer_->trajectory_for_armor(selected->aim_point->armor_id);
          if (trajectory != nullptr) {
            TrajectoryReferenceContext context;
            context.pose_epoch = pose_epoch_;
            context.reference_time_ec_us = reference_time_ec_us_;
            context.frame_time = timestamp;
            context.target_id = static_cast<int>(target.name) * 16 + selected->aim_point->armor_id;
            context.time_sync_valid = time_sync_valid_;
            context.enable_velocity = enable_velocity_feedforward_;
            context.enable_acceleration = enable_acceleration_feedforward_;
            context.fire_request = fire_request_;
            result.absolute_reference = derivative_filter_.make_reference(*trajectory, context);
            result.absolute_aim_point = trajectory->samples[0];
            const auto epoch_us = std::chrono::duration_cast<std::chrono::microseconds>(
              trajectory->reference_epoch.time_since_epoch()).count();
            const auto offset_us = std::chrono::duration_cast<std::chrono::microseconds>(
              trajectory->reference_epoch - timestamp).count();
            result.absolute_reference_vision_time_us = static_cast<std::uint32_t>(epoch_us);
            result.absolute_reference->reference_time_ec_us +=
              static_cast<std::uint32_t>(offset_us);
          } else {
            derivative_filter_.reset();
            result.absolute_reference = make_angle_only_reference(
              *selected->aim_point, pose_epoch_, reference_time_ec_us_, false);
            result.absolute_aim_point = *selected->aim_point;
          }
        } else {
          result.legacy_command = build_legacy_relative_command_for_selected(
            *selected, result.armors, target, timestamp);
        }
        has_last_aim_ = true;
        if (selected->aim_point->armor_id != last_aim_armor_id_) {
          last_command_switch_timestamp_ = timestamp;
        }
        last_aim_armor_id_ = selected->aim_point->armor_id;
        last_aim_center_ = selected->center;
        last_aim_polygon_ = result.aim_polygon;
        last_aim_distance_m_ = selected->distance;
        last_aim_pitch_drop_rad_ = selected->aim_point->pitch_drop_rad;
        last_aim_yaw_deg_ = result.legacy_command.yaw_deg;
        last_aim_pitch_deg_ = result.legacy_command.pitch_deg;
        last_aim_timestamp_ = timestamp;
      }
    } else {
      result.aim_block_reason = reject_reason;
      result.legacy_command.armor_x = fallback_center.x;
      result.legacy_command.armor_y = fallback_center.y;
      if (can_reuse_last && protocol_ == config::SerialProtocol::legacy_relative_v1) {
        result.aim_source = "reuse_last";
        result.aim_polygon = last_aim_polygon_;
        result.aim_center = last_aim_center_;
        result.aim_distance_m = last_aim_distance_m_;
        result.aim_pitch_drop_rad = last_aim_pitch_drop_rad_;
        result.aim_command_armor_id = last_aim_armor_id_;
        // EC 语义是"超阈值持续旋转":短暂无检测时发零刹停等检测回来,
        // 绝不能重放上一条 look,否则云台失明连转过冲(实测冲出 20+ 度)。
        result.legacy_command.has_target = true;
        result.legacy_command.yaw_deg = 0.0;
        result.legacy_command.pitch_deg = 0.0;
        result.legacy_command.armor_x = last_aim_center_.x;
        result.legacy_command.armor_y = last_aim_center_.y;
      }
    }
  }

  if (!result.aim_valid && result.aim_source == "none") {
    const auto center = choose_target_center(result.armors, result.targets, frame.size());
    result.legacy_command.armor_x = center.x;
    result.legacy_command.armor_y = center.y;
  }

  if (result.targets.empty()) {
    result.aim_source = "none";
    result.aim_block_reason = "no_target";
  }

  const bool tracker_locked =
    result.tracker_state == "tracking" || result.tracker_state == "temp_lost";
  if (!tracker_locked) {
    result.legacy_command.has_target = false;
    result.legacy_command.fire = false;
    result.legacy_command.yaw_deg = 0.0;
    result.legacy_command.pitch_deg = 0.0;
    result.absolute_reference.reset();
    result.aim_valid = false;
    if (result.aim_block_reason == "ready" || result.aim_source == "reuse_last") {
      result.aim_block_reason = "tracker_" + result.tracker_state;
    }
  }

  if (!result.aim_valid) {
    result.absolute_aim_point.reset();
    pitch_delta_ema_ = 0.0;
    derivative_filter_.reset();
    result.absolute_reference_vision_time_us.reset();
  }

  has_prev_frame_timestamp_ = true;
  prev_frame_timestamp_ = timestamp;
  has_gimbal_pose_ = false;
  return result;
}

protocol::AimPacketCommand AutoAimBridge::build_legacy_relative_command_for_selected(
  const CandidateSelection & selected, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Target & target, std::chrono::steady_clock::time_point timestamp)
{
  protocol::AimPacketCommand command;
  command.has_target = true;
  command.armor_x = selected.center.x;
  command.armor_y = selected.center.y;

  const auto matched_detection_center = choose_detection_center_trusting(
    armors, target.name, target.armor_type,
    cv::Point2f(
      static_cast<float>(selected.center.x), static_cast<float>(selected.center.y)));
  const cv::Point command_center = matched_detection_center.value_or(selected.center);

  cv::Point2f servo_center(
    static_cast<float>(command_center.x), static_cast<float>(command_center.y));
  bool pixel_lead_used = false;
  const auto armor_xyza_list = target.armor_xyza_list();
  if (
    lead_pixel_enable_ && lead_enable_ && matched_detection_center.has_value() &&
    selected.aim_point->armor_id >= 0 &&
    selected.aim_point->armor_id < static_cast<int>(armor_xyza_list.size()))
  {
    const auto & tracked_xyza = armor_xyza_list[selected.aim_point->armor_id];
    const auto tracked_polygon = solver_->reproject_armor_from_gimbal(
      tracked_xyza.head(3), tracked_xyza[3], target.armor_type, target.name);
    const auto tracked_center = polygon_center(tracked_polygon);
    const float lead_x = static_cast<float>(selected.center.x - tracked_center.x);
    const float lead_y = static_cast<float>(selected.center.y - tracked_center.y);
    constexpr float kPixelLeadClampPx = 100.0F;
    if (std::abs(lead_x) <= kPixelLeadClampPx && std::abs(lead_y) <= kPixelLeadClampPx) {
      servo_center += cv::Point2f(lead_x, lead_y);
      pixel_lead_used = true;
    }
  }

  const auto look = solver_->pixel_to_look_rad(
    static_cast<double>(servo_center.x), static_cast<double>(servo_center.y));
  const auto look_pitch =
    look.second + selected.aim_point->pitch_drop_rad - aim_pitch_offset_rad_;
  const auto command_deg = auto_aim::look_to_relative_command_deg(
    look.first + aim_yaw_offset_rad_, look_pitch);

  constexpr double kPitchEcUpdatePeriodS = 0.017;
  double pitch_frame_gain_scale = 1.0;
  if (has_prev_frame_timestamp_) {
    const double frame_dt_s = tools::delta_time(timestamp, prev_frame_timestamp_);
    if (frame_dt_s > kPitchEcUpdatePeriodS) {
      pitch_frame_gain_scale = kPitchEcUpdatePeriodS / frame_dt_s;
    }
  }

  if (pulse_modulation_enable_) {
    const Eigen::VectorXd & ekf_x = target.ekf_x();
    const double rr = ekf_x[0] * ekf_x[0] + ekf_x[2] * ekf_x[2];
    const double omega_rad_s =
      rr > 1e-6 ? (ekf_x[0] * ekf_x[3] - ekf_x[2] * ekf_x[1]) / rr : 0.0;
    double lead_s = 0.0;
    if (lead_enable_ && !pixel_lead_used) {
      const double dt_now = std::clamp(
        tools::delta_time(std::chrono::steady_clock::now(), timestamp), 0.0, 0.1);
      lead_s = dt_now + lead_comm_exec_ms_ / 1000.0;
      if (lead_include_fly_time_) {
        lead_s += selected.aim_point->fly_time;
      }
    }
    const double lead_yaw_deg =
      std::clamp(omega_rad_s * lead_s * 180.0 / CV_PI, -4.0, 4.0);
    double frame_dt_s = 0.022;
    if (has_prev_frame_timestamp_) {
      frame_dt_s =
        std::clamp(tools::delta_time(timestamp, prev_frame_timestamp_), 0.005, 0.1);
    }
    const double yaw_step_deg = pulse_rate_on_yaw_dps_ * frame_dt_s;
    const double pitch_step_deg = pulse_rate_on_pitch_dps_ * frame_dt_s;

    const double yaw_delta_raw = command_deg.first + lead_yaw_deg;
    yaw_delta_ema_ = 0.5 * yaw_delta_ema_ + 0.5 * yaw_delta_raw;
    const double yaw_delta_deg = yaw_delta_ema_;
    const double coast_full_deg =
      pulse_rate_on_yaw_dps_ * (lead_comm_exec_ms_ + stop_coast_ms_) / 1000.0;
    const double anticipation_deg = std::min(
      stop_anticipation_cap_deg_,
      stop_anticipation_scale_ * coast_full_deg * std::min(1.0, pulse_out_run_ / 6.0));
    const double pulse_threshold_deg = yaw_step_deg * 0.5 + anticipation_deg;
    const bool yaw_burst_idle = pulse_out_run_ == 0 && pulse_zero_run_ >= 2;
    const double yaw_effective_threshold =
      yaw_burst_idle ? std::max(pulse_threshold_deg, pulse_settle_band_yaw_deg_)
                     : pulse_threshold_deg;
    int want = 0;
    if (yaw_delta_deg > yaw_effective_threshold) {
      want = +1;
    } else if (yaw_delta_deg < -yaw_effective_threshold) {
      want = -1;
    }
    if (
      want != 0 && pulse_last_on_sign_ != 0 && want != pulse_last_on_sign_ &&
      pulse_zero_run_ < 3)
    {
      want = 0;
    }
    constexpr int kMaxYawPulseFrames = 2;
    if (want != 0 && pulse_out_run_ >= kMaxYawPulseFrames) {
      want = 0;
    }
    if (want == 0 && pulse_out_run_ == 1 && pulse_last_on_sign_ != 0) {
      want = pulse_last_on_sign_;
    }
    if (want != 0 && pulse_zero_run_ == 1) {
      want = 0;
    }
    if (want != 0) {
      ++pulse_out_run_;
      pulse_zero_run_ = 0;
      pulse_last_on_sign_ = want;
      const double yaw_error_beyond_stop =
        std::max(0.0, std::abs(yaw_delta_deg) - yaw_effective_threshold);
      const double yaw_command_magnitude = std::clamp(
        pulse_cmd_on_yaw_deg_ + pulse_yaw_proportional_gain_ * yaw_error_beyond_stop,
        pulse_cmd_on_yaw_deg_, pulse_cmd_max_yaw_deg_);
      command.yaw_deg =
        std::copysign(yaw_command_magnitude, static_cast<double>(want));
    } else {
      pulse_out_run_ = 0;
      ++pulse_zero_run_;
      command.yaw_deg = 0.0;
    }

    pitch_delta_ema_ = 0.5 * pitch_delta_ema_ + 0.5 * command_deg.second;
    if (!pitch_pulse_mode_) {
      const double pitch_error_magnitude = std::abs(pitch_delta_ema_);
      if (pitch_error_magnitude <= pulse_settle_band_pitch_deg_) {
        command.pitch_deg = 0.0;
      } else {
        command.pitch_deg = std::clamp(
          pitch_delta_ema_ * pitch_continuous_gain_ * pitch_frame_gain_scale,
          -pitch_continuous_max_deg_, pitch_continuous_max_deg_);
      }
    } else {
      const double pitch_coast_full_deg =
        pulse_rate_on_pitch_dps_ * (lead_comm_exec_ms_ + stop_coast_ms_) / 1000.0;
      const double pitch_anticipation_deg = std::min(
        stop_anticipation_cap_deg_,
        stop_anticipation_scale_ * pitch_coast_full_deg *
          std::min(1.0, pitch_pulse_out_run_ / 6.0));
      const double pitch_threshold_deg = pitch_step_deg * 0.5 + pitch_anticipation_deg;
      const bool pitch_burst_idle =
        pitch_pulse_out_run_ == 0 && pitch_pulse_zero_run_ >= 2;
      const double pitch_effective_threshold =
        pitch_burst_idle
          ? std::max(pitch_threshold_deg, pulse_settle_band_pitch_deg_)
          : pitch_threshold_deg;
      int want_pitch = 0;
      if (pitch_delta_ema_ > pitch_effective_threshold) {
        want_pitch = +1;
      } else if (pitch_delta_ema_ < -pitch_effective_threshold) {
        want_pitch = -1;
      }
      if (
        want_pitch != 0 && pitch_pulse_last_on_sign_ != 0 &&
        want_pitch != pitch_pulse_last_on_sign_ && pitch_pulse_zero_run_ < 3)
      {
        want_pitch = 0;
      }
      if (
        want_pitch == 0 && pitch_pulse_out_run_ == 1 &&
        pitch_pulse_last_on_sign_ != 0)
      {
        want_pitch = pitch_pulse_last_on_sign_;
      }
      if (want_pitch != 0 && pitch_pulse_zero_run_ == 1) {
        want_pitch = 0;
      }
      if (want_pitch != 0) {
        ++pitch_pulse_out_run_;
        pitch_pulse_zero_run_ = 0;
        pitch_pulse_last_on_sign_ = want_pitch;
        command.pitch_deg =
          want_pitch > 0 ? pulse_cmd_on_pitch_down_deg_ : -pulse_cmd_on_pitch_up_deg_;
      } else {
        pitch_pulse_out_run_ = 0;
        ++pitch_pulse_zero_run_;
        command.pitch_deg = 0.0;
      }
    }
  } else {
    constexpr double kPixelLookGain = 0.55;
    command.yaw_deg =
      command_deg.first * (relative_position_yaw_control_ ? 1.0 : kPixelLookGain);
    command.pitch_deg = command_deg.second * kPixelLookGain;
  }

  constexpr double kPitchTargetMaxDeg = 31.0;
  constexpr double kPitchTargetMinDeg = 10.0;
  constexpr double kPitchBackoffDeg = 1.5;
  if (gimbal_pitch_deg_ > kPitchTargetMaxDeg) {
    command.pitch_deg =
      std::min(command.pitch_deg, kPitchTargetMaxDeg - kPitchBackoffDeg - gimbal_pitch_deg_);
  } else if (gimbal_pitch_deg_ < kPitchTargetMinDeg) {
    command.pitch_deg =
      std::max(command.pitch_deg, kPitchTargetMinDeg + kPitchBackoffDeg - gimbal_pitch_deg_);
  } else {
    command.pitch_deg = std::clamp(
      command.pitch_deg, kPitchTargetMinDeg - gimbal_pitch_deg_,
      kPitchTargetMaxDeg - gimbal_pitch_deg_);
  }
  command.armor_x = command_center.x;
  command.armor_y = command_center.y;
  return command;
}

double AutoAimBridge::adaptive_detection_gate_px(
  double observed_scale_px, const std::vector<cv::Point2f> & polygon, bool same_control_armor) const
{
  const auto predicted_scale_px = polygon_scale_px(polygon);
  const auto reference_scale_px = std::max(
    {observed_scale_px, predicted_scale_px, aim_detection_delta_nominal_scale_px_});

  auto gate_px =
    aim_detection_delta_base_px_ * reference_scale_px /
    std::max(1.0, aim_detection_delta_nominal_scale_px_);
  if (same_control_armor) {
    gate_px += aim_stickiness_bonus_px_ * 0.25;
  }

  const auto gate_max_px = std::max(aim_detection_delta_min_px_, aim_detection_delta_max_px_);
  return std::clamp(gate_px, aim_detection_delta_min_px_, gate_max_px);
}

}  // namespace tracking
}  // namespace sf2
