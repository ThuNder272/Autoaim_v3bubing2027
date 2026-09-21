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
  tracker_ = std::make_unique<auto_aim::Tracker>(flattened_config_path_, *solver_);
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

  result.command.has_target = false;
  result.command.fire = false;
  result.command.yaw_deg = 0.0;
  result.command.pitch_deg = 0.0;
  result.command.armor_x = frame.cols / 2;
  result.command.armor_y = frame.rows / 2;
  result.aim_source = "none";
  result.aim_block_reason = result.targets.empty() ? "no_target" : "no_candidates";
  result.preview_source = "none";
  result.preview_dt_ms = preview_dt_s_ * 1e3;

  for (const auto & target : result.targets) {
    for (const auto & xyza : target.armor_xyza_list()) {
      result.tracked_polygons.emplace_back(
        solver_->reproject_armor_from_gimbal(xyza.head(3), xyza[3], target.armor_type, target.name));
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

    struct CandidateSelection
    {
      const auto_aim::AimPoint * aim_point = nullptr;
      std::vector<cv::Point2f> polygon;
      cv::Point center {};
      double distance = 0.0;
      double delta_fallback = 0.0;
      double delta_previous = 0.0;
      double score = 0.0;
      bool raw_preview = false;
    };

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
          solver_->reproject_armor_from_gimbal(xyza.head(3), xyza[3], target.armor_type, target.name);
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

      auto polygon = solver_->reproject_armor_from_gimbal(
        candidate.xyza.head(3), candidate.xyza[3], target.armor_type, target.name);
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
      result.command.armor_x = selected->center.x;
      result.command.armor_y = selected->center.y;
      if (!tracker_info.selected_observation_available) {
        result.command.has_target = false;
        result.aim_valid = false;
        result.aim_block_reason = "no_observation";
      } else if (!has_gimbal_pose_) {
        result.command.has_target = false;
        result.aim_valid = false;
        result.aim_block_reason = "no_gimbal_pose";
      } else {
        result.aim_valid = true;
        result.aim_source = "current";
        result.aim_block_reason = "ready";
        result.command.has_target = true;
        // This EC follows AutoAim_work: TX is a relative look, not FB+look.
        // The EKF reprojection (red box) can go stale while the gimbal slews,
        // so the closed loop must servo on the detection (yellow box) center;
        // aiming at the red center pitched the gimbal up until the armor slid
        // to the frame edge. Detection-first: exact name+type match, then
        // name-only, then any nearest detection; only fall back to the EKF
        // reprojection when no detection exists this frame.
        const auto matched_detection_center = choose_detection_center_trusting(
          result.armors, target.name, target.armor_type,
          cv::Point2f(
            static_cast<float>(selected->center.x), static_cast<float>(selected->center.y)));
        const cv::Point command_center = matched_detection_center.value_or(selected->center);
        // 像素前馈(瞄未来位置):伺服点 = 新鲜检测像素 + EKF 预测的"未来-当前"
        // 像素差(aim 候选[future+fly_time] 与当前状态各自重投影的差)。
        // 检测像素保证测量新鲜;EKF 差值是含旋转几何的非线性提前量(小陀螺时
        // 比线性 ω×t 准)。替代调制器的线性 ω 前馈(避免双重计入);不可用时
        // 回落线性前馈。仅在检测存在时叠加(reuse_last 时伺服点本身已是未来框)。
        cv::Point2f servo_center(
          static_cast<float>(command_center.x), static_cast<float>(command_center.y));
        bool pixel_lead_used = false;
        if (
          lead_pixel_enable_ && lead_enable_ && matched_detection_center.has_value() &&
          selected->aim_point->armor_id >= 0 &&
          selected->aim_point->armor_id < static_cast<int>(result.tracked_polygons.size())) {
          const auto tracked_center =
            polygon_center(result.tracked_polygons[selected->aim_point->armor_id]);
          const float lead_x = static_cast<float>(selected->center.x - tracked_center.x);
          const float lead_y = static_cast<float>(selected->center.y - tracked_center.y);
          // 前馈限幅:EKF 未收敛/发散时像素差不可信,超限即放弃并回落线性前馈
          constexpr float kPixelLeadClampPx = 100.0F;
          if (std::abs(lead_x) <= kPixelLeadClampPx && std::abs(lead_y) <= kPixelLeadClampPx) {
            servo_center += cv::Point2f(lead_x, lead_y);
            pixel_lead_used = true;
          }
        }
        const auto look = solver_->pixel_to_look_rad(
          static_cast<double>(servo_center.x), static_cast<double>(servo_center.y));
        // 弹道补偿:look pitch 上正,叠加超抬高角后伺服平衡点为装甲板低于画面中心一个
        // 落差角,即枪管轴线抬高于装甲板视线;固定靶测试时该角只随距离/弹速变化。
        // pitch_offset(正=压低)平移伺服平衡点,吸收静态恒定角偏差;打高设正值。
        // yaw_offset(正=瞄左)同理作用于 yaw 伺服平衡点;打偏左→负值。
        const auto look_pitch = look.second + selected->aim_point->pitch_drop_rad -
                                aim_pitch_offset_rad_;
        const auto command_deg = auto_aim::look_to_relative_command_deg(
          look.first + aim_yaw_offset_rad_, look_pitch);
        // The STM32 pitch task reapplies the latest relative pitch command to
        // its current position every ~17 ms. Scale by camera frame time so a
        // command held across several motor updates has roughly one frame's
        // intended correction rather than accumulating once per motor loop.
        constexpr double kPitchEcUpdatePeriodS = 0.017;
        double pitch_frame_gain_scale = 1.0;
        if (has_prev_frame_timestamp_) {
          const double frame_dt_s = tools::delta_time(timestamp, prev_frame_timestamp_);
          if (frame_dt_s > kPitchEcUpdatePeriodS) {
            pitch_frame_gain_scale = kPitchEcUpdatePeriodS / frame_dt_s;
          }
        }
        if (pulse_modulation_enable_) {
          // 速度前馈(线性,仅当像素前馈不可用时的回落路径):目标绕云台角速度 ×
          // (L1实测 + L2+EC启动 + 弹丸飞行)。EKF 状态 [x,vx,y,vy,...] 为整车
          // 中心,ω=(x·vy−y·vx)/(x²+y²)。
          const Eigen::VectorXd & ekf_x = target.ekf_x();
          const double rr = ekf_x[0] * ekf_x[0] + ekf_x[2] * ekf_x[2];
          const double omega_rad_s = rr > 1e-6 ? (ekf_x[0] * ekf_x[3] - ekf_x[2] * ekf_x[1]) / rr : 0.0;
          double lead_s = 0.0;
          if (lead_enable_ && !pixel_lead_used) {
            const double dt_now = std::clamp(
              tools::delta_time(std::chrono::steady_clock::now(), timestamp), 0.0, 0.1);
            lead_s = dt_now + lead_comm_exec_ms_ / 1000.0;
            if (lead_include_fly_time_) {
              lead_s += selected->aim_point->fly_time;
            }
          }
          // 前馈限幅:EKF 速度刚收敛/发散时避免wild提前量
          const double lead_yaw_deg =
            std::clamp(omega_rad_s * lead_s * 180.0 / CV_PI, -4.0, 4.0);
          // 单帧可执行步长 = 等效转速 × 实测帧周期(缺省 22ms)
          double frame_dt_s = 0.022;
          if (has_prev_frame_timestamp_) {
            frame_dt_s = std::clamp(tools::delta_time(timestamp, prev_frame_timestamp_), 0.005, 0.1);
          }
          const double yaw_step_deg = pulse_rate_on_yaw_dps_ * frame_dt_s;
          const double pitch_step_deg = pulse_rate_on_pitch_dps_ * frame_dt_s;
          // 期望修正 = 像素误差 look + 前馈,EMA 平滑抑制像素噪声;
          // 超过半步长发定幅脉冲,否则发 0。幅值恒高于两侧死区 → 左右执行对称化。
          const double yaw_delta_raw = command_deg.first + lead_yaw_deg;
          yaw_delta_ema_ = 0.5 * yaw_delta_ema_ + 0.5 * yaw_delta_raw;
          const double yaw_delta_deg = yaw_delta_ema_;
          // 防 chatter 状态机(2026-09-12 验证教训:堵转下 ±3° 相邻帧换向会触发
          // 驱动过流锁死):
          //  R1 换向必须先静默 >=3 帧(约 66ms);
          //  R2 最短开 2 帧(刚开 1 帧不许关);
          //  R3 最短关 2 帧(刚关 1 帧不许开)。
          // 停止预判:持续旋转时关断阈值抬高——指令归零后云台还要惯性滑行
          // stop_coast_ms(实测 p50≈90ms),且当前指令生效还有 lead_comm_exec_ms
          // 延迟,提前关断让滑行正好吃掉剩余误差。预判量随持续旋转时长增长
          // (短脉冲速度未起满,滑行短,全额预判会造成静态收敛残差)。
          const double coast_full_deg =
            pulse_rate_on_yaw_dps_ * (lead_comm_exec_ms_ + stop_coast_ms_) / 1000.0;
          // 缩放+封顶:全额预判≈2.1° 会形成同量级的跟随容忍带(用户实测
          // "跟不灵敏"),按比例取小并封顶,保留防过冲余量即可。
          const double anticipation_deg = std::min(
            stop_anticipation_cap_deg_,
            stop_anticipation_scale_ * coast_full_deg * std::min(1.0, pulse_out_run_ / 6.0));
          const double pulse_threshold_deg = yaw_step_deg * 0.5 + anticipation_deg;
          // 静止带:脉冲已静默时,误差不越过 settle_band 就不再起振(发零刹停)。
          // 双轴限幅环各自打猎叠加成持续晃动,带内牺牲少量压靶精度换全静止。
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
          if (want != 0 && pulse_last_on_sign_ != 0 && want != pulse_last_on_sign_ &&
              pulse_zero_run_ < 3) {
            want = 0;
          }
          // The EC treats a non-zero yaw correction as a velocity-producing
          // error, not as a one-shot position target. Never hold it forever
          // when feedback stalls: two camera frames form one bounded burst,
          // followed by the existing two-frame observation/braking window.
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
              pulse_cmd_on_yaw_deg_ +
                pulse_yaw_proportional_gain_ * yaw_error_beyond_stop,
              pulse_cmd_on_yaw_deg_, pulse_cmd_max_yaw_deg_);
            result.command.yaw_deg =
              std::copysign(yaw_command_magnitude, static_cast<double>(want));
          } else {
            pulse_out_run_ = 0;
            ++pulse_zero_run_;
            result.command.yaw_deg = 0.0;
          }
          // pitch:连续比例控制(2026-09-13 定案,依据 EC 源码 Gimbal.c LOCK 分支)。
          // EC 的 pitch 是增量位置伺服:目标=当前+aim_pitch,无死区,0.01° 都立即
          // 执行——与 yaw 的 bang-bang(超阈值持续旋转)完全不同。给 pitch 发
          // 定幅脉冲 = 每包让云台跳一个脉冲幅(实测 0↔2.4° 打摆+缓慢漂移+
          // 跟不上),必须发平滑的比例修正。EMA 抑制像素噪声;gain 即闭环增益,
          // 太小跟得慢、太大过冲。pitch_pulse_mode=true 可回退试验脉冲方案。
          pitch_delta_ema_ = 0.5 * pitch_delta_ema_ + 0.5 * command_deg.second;
          if (!pitch_pulse_mode_) {
            const double pitch_error_magnitude = std::abs(pitch_delta_ema_);
            if (pitch_error_magnitude <= pulse_settle_band_pitch_deg_) {
              result.command.pitch_deg = 0.0;
            } else {
              result.command.pitch_deg = std::clamp(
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
            const bool pitch_burst_idle = pitch_pulse_out_run_ == 0 && pitch_pulse_zero_run_ >= 2;
            const double pitch_effective_threshold =
              pitch_burst_idle ? std::max(pitch_threshold_deg, pulse_settle_band_pitch_deg_)
                               : pitch_threshold_deg;
            int want_pitch = 0;
            if (pitch_delta_ema_ > pitch_effective_threshold) {
              want_pitch = +1;
            } else if (pitch_delta_ema_ < -pitch_effective_threshold) {
              want_pitch = -1;
            }
            if (want_pitch != 0 && pitch_pulse_last_on_sign_ != 0 &&
                want_pitch != pitch_pulse_last_on_sign_ && pitch_pulse_zero_run_ < 3) {
              want_pitch = 0;
            }
            if (want_pitch == 0 && pitch_pulse_out_run_ == 1 && pitch_pulse_last_on_sign_ != 0) {
              want_pitch = pitch_pulse_last_on_sign_;
            }
            if (want_pitch != 0 && pitch_pulse_zero_run_ == 1) {
              want_pitch = 0;
            }
            if (want_pitch != 0) {
              ++pitch_pulse_out_run_;
              pitch_pulse_zero_run_ = 0;
              pitch_pulse_last_on_sign_ = want_pitch;
              result.command.pitch_deg =
                want_pitch > 0 ? pulse_cmd_on_pitch_down_deg_ : -pulse_cmd_on_pitch_up_deg_;
            } else {
              pitch_pulse_out_run_ = 0;
              ++pitch_pulse_zero_run_;
              result.command.pitch_deg = 0.0;
            }
          }
        } else {
          // 旧 bang-bang EC 保留 0.55 阻尼；relative_position 必须发送完整相机
          // 相对角，由 EC 以当前编码器为基准生成内部位置目标。pitch 仍沿用旧增益。
          constexpr double kPixelLookGain = 0.55;
          result.command.yaw_deg = command_deg.first *
                                   (relative_position_yaw_control_ ? 1.0 : kPixelLookGain);
          result.command.pitch_deg = command_deg.second * kPixelLookGain;
        }
        // 俯仰软限位:EC 硬限位 9~32°(编码器低头为正)。跟踪目标夹进 [10,31]°;
        // 一旦越过软限位,给一个超过 EC 俯仰启动死区(~1.5°)的强力退开指令,
        // 否则小指令执行不动,pitch 会趴过限位堵转(实测爬到 32.1° 并偶发回弹)。
        constexpr double kPitchTargetMaxDeg = 31.0;
        constexpr double kPitchTargetMinDeg = 10.0;
        constexpr double kPitchBackoffDeg = 1.5;
        if (gimbal_pitch_deg_ > kPitchTargetMaxDeg) {
          result.command.pitch_deg =
            std::min(result.command.pitch_deg, kPitchTargetMaxDeg - kPitchBackoffDeg - gimbal_pitch_deg_);
        } else if (gimbal_pitch_deg_ < kPitchTargetMinDeg) {
          result.command.pitch_deg =
            std::max(result.command.pitch_deg, kPitchTargetMinDeg + kPitchBackoffDeg - gimbal_pitch_deg_);
        } else {
          result.command.pitch_deg = std::clamp(
            result.command.pitch_deg, kPitchTargetMinDeg - gimbal_pitch_deg_,
            kPitchTargetMaxDeg - gimbal_pitch_deg_);
        }
        // 注:曾尝试在此加"防卡死脉冲"(小误差持续时发 1.9° 踢一脚),但该 EC
        // 俯仰静摩擦死区实测 ≥1.9°,脉冲平时执行不动、偶尔落地反而造成
        // 突然跳抬且回不去(靶车来回 10 次后莫名上抬的根源),已移除。
        // ±1° 残余精度的根治需电控提高俯仰 MIT kp(Gimbal.c:533 第5参数)。
        result.command.armor_x = command_center.x;
        result.command.armor_y = command_center.y;

        has_last_aim_ = true;
        if (selected->aim_point->armor_id != last_aim_armor_id_) {
          last_command_switch_timestamp_ = timestamp;
        }
        last_aim_armor_id_ = selected->aim_point->armor_id;
        last_aim_center_ = selected->center;
        last_aim_polygon_ = result.aim_polygon;
        last_aim_distance_m_ = selected->distance;
        last_aim_pitch_drop_rad_ = selected->aim_point->pitch_drop_rad;
        last_aim_yaw_deg_ = result.command.yaw_deg;
        last_aim_pitch_deg_ = result.command.pitch_deg;
        last_aim_timestamp_ = timestamp;
      }
    } else {
      result.aim_block_reason = reject_reason;
      result.command.armor_x = fallback_center.x;
      result.command.armor_y = fallback_center.y;
      if (can_reuse_last) {
        result.aim_source = "reuse_last";
        result.aim_polygon = last_aim_polygon_;
        result.aim_center = last_aim_center_;
        result.aim_distance_m = last_aim_distance_m_;
        result.aim_pitch_drop_rad = last_aim_pitch_drop_rad_;
        result.aim_command_armor_id = last_aim_armor_id_;
        // EC 语义是"超阈值持续旋转":短暂无检测时发零刹停等检测回来,
        // 绝不能重放上一条 look,否则云台失明连转过冲(实测冲出 20+ 度)。
        result.command.has_target = true;
        result.command.yaw_deg = 0.0;
        result.command.pitch_deg = 0.0;
        result.command.armor_x = last_aim_center_.x;
        result.command.armor_y = last_aim_center_.y;
      }
    }
  }

  if (!result.aim_valid && result.aim_source == "none") {
    const auto center = choose_target_center(result.armors, result.targets, frame.size());
    result.command.armor_x = center.x;
    result.command.armor_y = center.y;
  }

  if (result.targets.empty()) {
    result.aim_source = "none";
    result.aim_block_reason = "no_target";
  }

  const bool tracker_locked =
    result.tracker_state == "tracking" || result.tracker_state == "temp_lost";
  if (!tracker_locked) {
    result.command.has_target = false;
    result.command.fire = false;
    result.command.yaw_deg = 0.0;
    result.command.pitch_deg = 0.0;
    result.aim_valid = false;
    if (result.aim_block_reason == "ready" || result.aim_source == "reuse_last") {
      result.aim_block_reason = "tracker_" + result.tracker_state;
    }
  }

  if (!result.aim_valid) {
    pitch_delta_ema_ = 0.0;
  }

  has_prev_frame_timestamp_ = true;
  prev_frame_timestamp_ = timestamp;
  has_gimbal_pose_ = false;
  return result;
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
