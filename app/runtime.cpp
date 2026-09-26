#include "app/runtime.hpp"

#include "app/display.hpp"
#include "app/profiler.hpp"
#include "app/uart_command_policy.hpp"
#include "app/uart_diagnostics.hpp"
#include "app/yaw_continuity.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

#include "gimbal_v3_wire.h"

namespace sf2
{
namespace app
{

V3RuntimePolicy::V3RuntimePolicy(
  const bool v3_control_enable, const std::uint16_t state_timeout_ms)
: v3_control_enable_(v3_control_enable), state_timeout_ms_(state_timeout_ms)
{
}

bool V3RuntimePolicy::control_enable(const bool requested) const
{
  return v3_control_enable_ && requested;
}

std::optional<io::GimbalV3Pose> V3RuntimePolicy::frame_pose(
  const io::GimbalV3Link & link, std::uint32_t frame_vision_time_us) const
{
  // A receipt-time image needs a future 100 Hz state sample, including its
  // UART transit time. Inference usually supplies that delay; cap any residual
  // wait at 30 ms and never extrapolate or reuse an unmatched latest attitude.
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::min<std::uint16_t>(30, state_timeout_ms_));
  do {
    if (!link.clock_sync_valid()) return std::nullopt;
    if (const auto pose = link.pose_at(frame_vision_time_us)) return pose;
    if (std::chrono::steady_clock::now() >= deadline) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  } while (true);
  return std::nullopt;
}

std::uint32_t V3RuntimePolicy::reference_vision_time_us(
  const tracking::TrackResult & result, std::uint32_t frame_vision_time_us)
{
  return result.absolute_reference && result.absolute_reference_vision_time_us ?
    *result.absolute_reference_vision_time_us : frame_vision_time_us;
}

bool V3RuntimePolicy::fire_allowed(
  const protocol::GimbalState & state, const protocol::GimbalReference & reference,
  const bool state_fresh, const bool clock_sync_valid) const
{
  constexpr std::uint16_t kImuValid = 1u << 0;
  constexpr std::uint16_t kUnsafeFlags =
    (1u << 4) | (1u << 5) | (1u << 6) | (1u << 8) | (1u << 9) | (1u << 10) |
    (1u << 11) | (1u << 12);
  return state_fresh && clock_sync_valid && reference.time_sync_valid &&
         reference.target_valid && state.pose_epoch == reference.pose_epoch &&
         state.command_age_ms <= state_timeout_ms_ && state.attitude_valid &&
         (state.status_flags & kImuValid) != 0u &&
         state.control_mode == GIMBAL_V3_CONTROL_MODE_AUTO_TRACK &&
         (state.status_flags & kUnsafeFlags) == 0u;
}

bool V3RuntimePolicy::pose_usable(
  const std::optional<io::GimbalV3Pose> & pose,
  const std::optional<protocol::GimbalState> & state, const bool state_fresh,
  const bool clock_sync_valid) const
{
  return pose.has_value() && state.has_value() && state_fresh && clock_sync_valid &&
         state->attitude_valid && pose->pose_epoch == state->pose_epoch;
}

protocol::GimbalReference V3RuntimePolicy::apply_output_policy(
  protocol::GimbalReference reference, const bool fire_allowed) const
{
  reference.control_enable = control_enable(reference.control_enable);
  reference.fire_request =
    reference.control_enable && reference.fire_request && fire_allowed;
  return reference;
}

protocol::GimbalReference V3RuntimePolicy::make_state_hold(
  const protocol::GimbalState & state) const
{
  protocol::GimbalReference reference;
  reference.pose_epoch = state.pose_epoch;
  reference.control_enable = control_enable(true);
  reference.yaw_rad = state.yaw_rad;
  reference.pitch_down_rad = state.pitch_down_rad;
  return reference;
}

Runtime::Runtime(const std::string & config_path, const std::string & enemy_color_override)
: config_path_(config_path),
  config_(load_config(config_path)),
  camera_(config_path),
  uart_(
    config_.serial_protocol == tracking::config::SerialProtocol::legacy_relative_v1
      ? std::make_unique<io::UartLink>(config_path)
      : nullptr),
  gimbal_v3_(
    config_.serial_protocol == tracking::config::SerialProtocol::absolute_inertial_v3
      ? std::make_unique<io::GimbalV3Link>(config_.serial_port, config_.serial_baud)
      : nullptr),
  v3_policy_(config_.v3_control_enable, config_.v3_state_timeout_ms),
  detector_(config_path, enemy_color_override),
  bridge_(config_path, enemy_color_override),
  fire_controller_(config_path),
  trace_writer_(config_path),
  session_recorder_(config_path),
  latency_plot_(config_.latency_viz)
{
  if (gimbal_v3_) {
    v3_publisher_ = std::make_unique<V3CommandPublisher>(
      *gimbal_v3_, fire_controller_, config_.v3_control_enable,
      std::chrono::milliseconds(10), true,
      std::chrono::milliseconds(config_.v3_state_timeout_ms));
  }
}

RuntimeConfig Runtime::load_config(const std::string & config_path) const
{
  RuntimeConfig cfg;
  const auto yaml = YAML::LoadFile(config_path);
  const auto migration = tracking::config::load_migration_config(yaml);
  cfg.serial_protocol = migration.serial_protocol;
  cfg.require_quaternion = migration.require_quaternion;
  cfg.v3_control_enable = migration.v3_control_enable;
  if (yaml["serial"]["port"]) {
    cfg.serial_port = yaml["serial"]["port"].as<std::string>();
  }
  if (yaml["serial"]["baud"]) {
    cfg.serial_baud = yaml["serial"]["baud"].as<int>();
  }
  if (yaml["serial"]["state_timeout_ms"]) {
    cfg.v3_state_timeout_ms = static_cast<std::uint16_t>(
      std::clamp(yaml["serial"]["state_timeout_ms"].as<int>(), 0, 65535));
  }
  if (yaml["serial"]["fixed_bullet_speed"]) {
    cfg.fixed_bullet_speed_m_s = yaml["serial"]["fixed_bullet_speed"].as<double>();
  }
  if (
    cfg.serial_protocol == tracking::config::SerialProtocol::absolute_inertial_v3 &&
    cfg.serial_port.empty())
  {
    throw std::runtime_error("absolute_inertial_v3 requires serial.port");
  }
  if (yaml["auto_aim"] && yaml["auto_aim"]["enabled"] && !yaml["auto_aim"]["enabled"].as<bool>()) {
    throw std::runtime_error("current runtime requires auto_aim.enabled to be true");
  }
  cfg.show_window = yaml["runtime"]["show_window"] ? yaml["runtime"]["show_window"].as<bool>() : true;
  cfg.window_name = yaml["runtime"]["window_name"] ? yaml["runtime"]["window_name"].as<std::string>() : "specific_fire_2_cpp";
  cfg.max_frames = yaml["runtime"]["max_frames"] ? yaml["runtime"]["max_frames"].as<int>() : 0;
  cfg.show_tx = yaml["runtime"]["show_tx"] ? yaml["runtime"]["show_tx"].as<bool>() : true;
  cfg.show_debug_text = yaml["runtime"]["show_debug_text"] ? yaml["runtime"]["show_debug_text"].as<bool>() : true;
  cfg.profile_timing = yaml["runtime"]["profile_timing"] ? yaml["runtime"]["profile_timing"].as<bool>() : false;
  cfg.profile_interval = yaml["runtime"]["profile_interval"] ? yaml["runtime"]["profile_interval"].as<int>() : 60;
  cfg.lost_threshold = yaml["aim"]["lost_threshold"] ? yaml["aim"]["lost_threshold"].as<int>() : 5;
  cfg.pose_time_offset_ms =
    yaml["serial"]["pose_time_offset_ms"] ? yaml["serial"]["pose_time_offset_ms"].as<double>() : 0.0;
  if (yaml["serial"] && yaml["serial"]["uart_max_step_yaw_deg"]) {
    cfg.uart_max_step_yaw_deg = yaml["serial"]["uart_max_step_yaw_deg"].as<double>();
  } else if (yaml["fire"] && yaml["fire"]["max_command_step_yaw_deg"]) {
    cfg.uart_max_step_yaw_deg = yaml["fire"]["max_command_step_yaw_deg"].as<double>();
  }
  if (yaml["serial"] && yaml["serial"]["uart_max_step_pitch_deg"]) {
    cfg.uart_max_step_pitch_deg = yaml["serial"]["uart_max_step_pitch_deg"].as<double>();
  } else if (yaml["fire"] && yaml["fire"]["max_command_step_pitch_deg"]) {
    cfg.uart_max_step_pitch_deg = yaml["fire"]["max_command_step_pitch_deg"].as<double>();
  }
  if (yaml["serial"] && yaml["serial"]["uart_deadzone_yaw_deg"]) {
    cfg.uart_deadzone_yaw_deg = yaml["serial"]["uart_deadzone_yaw_deg"].as<double>();
  }
  if (yaml["serial"] && yaml["serial"]["uart_deadzone_pitch_deg"]) {
    cfg.uart_deadzone_pitch_deg = yaml["serial"]["uart_deadzone_pitch_deg"].as<double>();
  }
  if (yaml["serial"] && yaml["serial"]["yaw_control_mode"]) {
    cfg.yaw_control_mode =
      parse_yaw_control_mode(yaml["serial"]["yaw_control_mode"].as<std::string>());
  }
  // 旧 bang-bang EC 的无目标行为；relative_position 与 scan 冲突。
  // aim/auto_aim 优先,serial 兜底。
  if (yaml["aim"] && yaml["aim"]["no_target_scan"]) {
    cfg.no_target_scan = yaml["aim"]["no_target_scan"].as<bool>();
  } else if (yaml["auto_aim"] && yaml["auto_aim"]["no_target_scan"]) {
    cfg.no_target_scan = yaml["auto_aim"]["no_target_scan"].as<bool>();
  } else if (yaml["serial"] && yaml["serial"]["no_target_scan"]) {
    cfg.no_target_scan = yaml["serial"]["no_target_scan"].as<bool>();
  }
  validate_yaw_control_config(cfg.yaw_control_mode, cfg.no_target_scan);

  if (yaml["latency_viz"]) {
    const auto & lv = yaml["latency_viz"];
    cfg.latency_viz.enabled = lv["enabled"] ? lv["enabled"].as<bool>() : false;
    cfg.latency_viz.window_seconds = lv["window_seconds"] ? lv["window_seconds"].as<double>() : 5.0;
    cfg.latency_viz.csv_enabled = lv["csv_enabled"] ? lv["csv_enabled"].as<bool>() : false;
    if (lv["csv_path"]) {
      const auto raw_path = lv["csv_path"].as<std::string>();
      if (!raw_path.empty()) {
        const auto path = std::filesystem::path(raw_path);
        cfg.latency_viz.csv_path =
          path.is_absolute()
            ? path.string()
            : (std::filesystem::path(config_path).parent_path() / path).lexically_normal().string();
      }
    }
  }
  return cfg;
}

int Runtime::run()
{
  if (config_.show_window) {
    cv::namedWindow(config_.window_name, cv::WINDOW_AUTOSIZE);
  }

  while (true) {
    if (config_.max_frames > 0 && frame_index_ >= static_cast<std::uint64_t>(config_.max_frames)) {
      break;
    }

    const auto loop_start = std::chrono::steady_clock::now();
    cv::Mat frame;
    std::chrono::steady_clock::time_point timestamp;
    if (!camera_.read(frame, timestamp)) {
      continue;
    }
    profiler_.tick_fps();
    ++frame_index_;
    session_recorder_.write_frame(frame_index_, timestamp, frame);

    const bool v3_mode =
      config_.serial_protocol == tracking::config::SerialProtocol::absolute_inertial_v3;
    io::Feedback feedback;
    bool feedback_fresh = false;
    std::optional<io::PoseLookup> pose_lookup;
    std::optional<io::GimbalV3Pose> v3_pose;
    std::optional<io::GimbalV3StateSample> v3_state_sample;
    std::optional<protocol::GimbalState> v3_state;
    bool v3_state_fresh = false;
    bool v3_clock_sync_valid = false;
    bool v3_pose_usable = false;
    const auto frame_vision_time_us = static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(timestamp.time_since_epoch()).count());
    double bullet_speed_m_s = config_.fixed_bullet_speed_m_s;

    const auto detections = detector_.detect(frame);
    const auto detector_total_ms = detector_.last_total_ms();
    const auto detector_pre_ms = detector_.last_preprocess_ms();
    const auto detector_forward_ms = detector_.last_forward_ms();
    const auto detector_post_ms = detector_.last_postprocess_ms();

    if (!v3_mode) {
      feedback = uart_->latest_feedback();
      feedback_fresh = uart_->feedback_fresh();
      const auto pose_query_time =
        timestamp - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                      std::chrono::duration<double, std::milli>(config_.pose_time_offset_ms));
      pose_lookup = uart_->pose_at(pose_query_time);
      if (pose_lookup.has_value()) {
        if (pose_lookup->has_quaternion) {
          bridge_.set_gimbal_quaternion(pose_lookup->quaternion);
        } else {
          bridge_.set_gimbal_euler_deg(pose_lookup->yaw_deg, pose_lookup->pitch_deg);
        }
      }
      if (feedback.valid) {
        bridge_.set_command_euler_deg(feedback.yaw_deg, feedback.pitch_deg);
      } else if (pose_lookup.has_value()) {
        bridge_.set_command_euler_deg(pose_lookup->yaw_deg, pose_lookup->pitch_deg);
      }
      bullet_speed_m_s = uart_->bullet_speed();
    } else {
      v3_pose = v3_policy_.frame_pose(*gimbal_v3_, frame_vision_time_us);
      v3_state_sample = gimbal_v3_->latest_state_sample();
      if (v3_state_sample) {
        v3_state = v3_state_sample->state;
        const auto now = std::chrono::steady_clock::now();
        v3_state_fresh =
          now >= v3_state_sample->received_at &&
          now - v3_state_sample->received_at <=
            std::chrono::milliseconds(config_.v3_state_timeout_ms);
      }
      v3_clock_sync_valid = gimbal_v3_->clock_sync_valid();
      v3_pose_usable =
        v3_policy_.pose_usable(v3_pose, v3_state, v3_state_fresh, v3_clock_sync_valid) &&
        v3_pose->clock_generation == gimbal_v3_->clock_sync_generation();
      if (v3_pose_usable) {
        bridge_.set_gimbal_quaternion(v3_pose->attitude);
        bridge_.set_command_euler_deg(
          v3_pose->yaw_rad * 180.0 / std::numbers::pi,
          -v3_pose->pitch_down_rad * 180.0 / std::numbers::pi);
        if (v3_state->bullet_speed_m_s > 0.0) {
          bullet_speed_m_s = v3_state->bullet_speed_m_s;
        }
      }
      const auto reference_time = gimbal_v3_->ec_time_for(frame_vision_time_us);
      bridge_.set_absolute_reference_context(
        v3_pose_usable ? v3_pose->pose_epoch : 0u, reference_time.value_or(0u), false,
        v3_clock_sync_valid && reference_time.has_value());
    }

    const auto track_start = std::chrono::steady_clock::now();
    static const std::vector<vision::Detection2D> no_detections;
    const auto & process_detections = !v3_mode || v3_pose_usable ? detections : no_detections;
    auto track_result = bridge_.process_frame(
      frame, process_detections, timestamp, bullet_speed_m_s, !camera_.opened_from_file());
    if (v3_mode && !v3_pose_usable) {
      track_result.absolute_reference.reset();
      track_result.aim_valid = false;
      track_result.aim_block_reason = "v3_pose_unavailable";
    }
    const auto track_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - track_start).count();

    protocol::AimPacketCommand packet_command = track_result.legacy_command;
    DebugFrameState debug_state {};
    debug_state.frame_id = frame_index_;
    debug_state.detection_count = static_cast<int>(detections.size());
    debug_state.status =
      (v3_mode ? track_result.absolute_reference.has_value() :
       track_result.legacy_command.has_target) ? "TRACKING" : "NO_TARGET";
    debug_state.source = "AUTO_AIM";
    debug_state.tracker_state = track_result.tracker_state;
    debug_state.tracked_target_count = static_cast<int>(track_result.targets.size());
    debug_state.tracker_confirmed_armor_id = track_result.tracker_confirmed_armor_id;
    debug_state.tracker_selected_area_ratio = track_result.tracker_selected_area_ratio;
    debug_state.tracker_selected_score = track_result.tracker_selected_score;
    debug_state.tracker_keep_last_id = track_result.tracker_keep_last_id;
    debug_state.spin_mode = track_result.spin_mode;
    debug_state.target_angular_speed_rad_s = track_result.target_angular_speed_rad_s;
    debug_state.aim_valid = track_result.aim_valid;
    debug_state.aim_source = track_result.aim_source;
    debug_state.aim_block_reason = track_result.aim_block_reason;
    debug_state.aim_selected_armor_id = track_result.aim_selected_armor_id;
    debug_state.aim_command_armor_id = track_result.aim_command_armor_id;
    debug_state.aim_center_delta_px = track_result.aim_center_delta_px;
    debug_state.preview_available = track_result.preview_available;
    debug_state.preview_source = track_result.preview_source;
    debug_state.preview_selected_armor_id = track_result.preview_selected_armor_id;
    debug_state.preview_center_delta_px = track_result.preview_center_delta_px;
    debug_state.preview_reuse_age_ms = track_result.preview_reuse_age_ms;
    debug_state.preview_dt_ms = track_result.preview_dt_ms;
    debug_state.pnp_source = track_result.pnp_source;
    debug_state.selected_observation_available = track_result.selected_observation_available;
    debug_state.selected_observation_armor_id = track_result.selected_observation_armor_id;
    debug_state.selected_observation_pnp_valid = track_result.selected_observation_pnp_valid;
    debug_state.selected_observation_pnp_error = track_result.selected_observation_pnp_error;
    debug_state.selected_observation_used_bbox_fallback =
      track_result.selected_observation_used_bbox_fallback;
    debug_state.aim_distance_m = track_result.aim_distance_m;
    debug_state.aim_pitch_drop_rad = track_result.aim_pitch_drop_rad;
    debug_state.uart_open = v3_mode || uart_->is_open();
    debug_state.feedback_valid = v3_mode ? v3_state.has_value() : feedback.valid;
    debug_state.feedback_mode =
      v3_mode && v3_state ? v3_state->control_mode : feedback.mode;
    debug_state.feedback_shoot = !v3_mode && feedback.shoot;
    debug_state.feedback_yaw_deg =
      v3_mode && v3_state ? v3_state->yaw_rad * 180.0 / std::numbers::pi : feedback.yaw_deg;
    debug_state.feedback_pitch_deg =
      v3_mode && v3_state
        ? -v3_state->pitch_down_rad * 180.0 / std::numbers::pi
        : feedback.pitch_deg;
    debug_state.feedback_yaw_rate_dps =
      v3_mode && v3_state
        ? v3_state->yaw_rate_rad_s * 180.0 / std::numbers::pi
        : feedback.yaw_rate_dps;
    debug_state.feedback_pitch_rate_dps =
      v3_mode && v3_state
        ? -v3_state->pitch_down_rate_rad_s * 180.0 / std::numbers::pi
        : feedback.pitch_rate_dps;
    debug_state.bullet_speed_mps = bullet_speed_m_s;
    debug_state.fps_estimate = profiler_.fps_value();
    debug_state.ec_feedback_fresh = v3_mode ? v3_pose_usable : pose_lookup.has_value();
    debug_state.pose_query_time_offset_ms = config_.pose_time_offset_ms;
    debug_state.detector_total_ms = detector_total_ms;
    debug_state.detector_pre_ms = detector_pre_ms;
    debug_state.detector_forward_ms = detector_forward_ms;
    debug_state.detector_post_ms = detector_post_ms;
    debug_state.track_ms = track_ms;
    if (pose_lookup.has_value()) {
      debug_state.pose_source = pose_lookup->source;
      debug_state.pose_lookup_mode = pose_lookup->mode;
      debug_state.pose_query_age_ms = pose_lookup->query_age_ms;
      debug_state.pose_feedback_age_ms = pose_lookup->feedback_age_ms;
      debug_state.pose_has_quaternion = pose_lookup->has_quaternion;
      debug_state.pose_yaw_deg = pose_lookup->yaw_deg;
      debug_state.pose_pitch_deg = pose_lookup->pitch_deg;
    } else if (v3_pose_usable) {
      debug_state.pose_source = "gimbal_v3";
      debug_state.pose_lookup_mode = "interpolated_quaternion";
      debug_state.pose_has_quaternion = true;
      debug_state.pose_yaw_deg = v3_pose->yaw_rad * 180.0 / std::numbers::pi;
      debug_state.pose_pitch_deg =
        -v3_pose->pitch_down_rad * 180.0 / std::numbers::pi;
    }

    if (!detections.empty()) {
      const auto & detection = detections.front();
      debug_state.detection_confidence = detection.confidence;
      debug_state.quad_confidence = detection.quad_confidence;
      debug_state.label = detection.label;
    }

    tracking::FireDecision fire_decision;
    if (!v3_mode) {
      UartCommandState uart_command_state = UartCommandState::NoTarget;
      const bool executable_yaw_target = has_executable_yaw_target(
        config_.yaw_control_mode, packet_command.has_target, track_result.aim_valid);
      if (executable_yaw_target) {
        lost_count_ = 0;
        uart_command_state = UartCommandState::Tracking;
      } else {
        if (lost_count_ < std::numeric_limits<int>::max()) {
          ++lost_count_;
        }
        if (has_valid_command_ && lost_count_ < config_.lost_threshold) {
          uart_command_state = UartCommandState::Hold;
          debug_state.status = "HOLD";
        }
      }
      const bool hold_active = uart_command_state == UartCommandState::Hold;

      auto fire_feedback = feedback;
      if (uart_->simulate_feedback()) {
        fire_feedback.valid = true;
        fire_feedback.yaw_deg = packet_command.yaw_deg;
        fire_feedback.pitch_deg = packet_command.pitch_deg;
        fire_feedback.yaw_rate_dps = 0.0;
        fire_feedback.pitch_rate_dps = 0.0;
      }
      fire_decision = fire_controller_.decide(
        track_result, packet_command, fire_feedback, feedback_fresh,
        uart_->simulate_feedback(), hold_active);
      packet_command.fire =
        uart_command_state == UartCommandState::Tracking ? fire_decision.fire : false;
      if (uart_command_state == UartCommandState::Tracking) {
        has_valid_command_ = true;
      }
      if (uart_command_state == UartCommandState::Tracking && !last_wire_command_.has_value()) {
        auto seed = packet_command;
        seed.yaw_deg = 0.0;
        seed.pitch_deg = 0.0;
        last_wire_command_ = seed;
      }
      if (uart_command_state == UartCommandState::NoTarget) {
        packet_command.fire = false;
      }
      packet_command = apply_uart_command_policy(
        packet_command, uart_command_state, frame.cols, frame.rows, last_wire_command_,
        UartCommandLimits{
          config_.uart_max_step_yaw_deg, config_.uart_max_step_pitch_deg,
          config_.uart_deadzone_yaw_deg, config_.uart_deadzone_pitch_deg,
          config_.no_target_scan, config_.yaw_control_mode});
      if (should_retain_last_wire(config_.yaw_control_mode, packet_command.has_target)) {
        last_wire_command_ = packet_command;
      } else {
        last_wire_command_.reset();
      }
      debug_state.has_target = packet_command.has_target;
      debug_state.fire = packet_command.fire;
      debug_state.yaw_deg = packet_command.yaw_deg;
      debug_state.pitch_deg = packet_command.pitch_deg;
    } else {
      std::optional<protocol::GimbalReference> desired_reference;
      if (v3_pose_usable && track_result.absolute_reference.has_value()) {
        desired_reference = *track_result.absolute_reference;
      } else if (
        v3_state.has_value() && v3_state_fresh && v3_clock_sync_valid &&
        v3_state->attitude_valid &&
        (!v3_pose.has_value() || v3_pose->pose_epoch == v3_state->pose_epoch))
      {
        desired_reference = v3_policy_.make_state_hold(*v3_state);
        debug_state.status = "HOLD";
        if (!v3_pose_usable) {
          debug_state.status = "NO_POSE_HOLD";
        }
      } else {
        debug_state.status = "NO_POSE";
      }
      if (desired_reference) {
        desired_reference->control_enable = true;
        desired_reference->fire_request = true;
        v3_publisher_->update(
          {*desired_reference,
            V3RuntimePolicy::reference_vision_time_us(track_result, frame_vision_time_us),
            track_result.aim_command_armor_id, track_result.absolute_aim_point,
            v3_pose ? std::optional<std::uint64_t>(v3_pose->clock_generation) : std::nullopt});
        debug_state.has_target = desired_reference->target_valid;
        debug_state.yaw_deg = desired_reference->yaw_rad * 180.0 / std::numbers::pi;
        debug_state.pitch_deg =
          -desired_reference->pitch_down_rad * 180.0 / std::numbers::pi;
      } else {
        v3_publisher_->clear();
      }
      const auto publish_record = v3_publisher_->latest_record();
      fire_decision = publish_record.fire_decision;
      populate_v3_debug(debug_state, publish_record);
    }
    debug_state.fire_state = tracking::FireController::state_name(fire_decision.state);
    debug_state.fire_block_reason = fire_decision.block_reason;
    debug_state.fire_enabled = fire_decision.enabled;
    debug_state.fire_yaw_error_deg = fire_decision.yaw_error_deg;
    debug_state.fire_pitch_error_deg = fire_decision.pitch_error_deg;
    debug_state.fire_stable_count = fire_decision.stable_count;

    if (!v3_mode) {
      // Legacy continuity metrics compare relative commands with legacy feedback.
      yaw_continuity_.push(
        timestamp, feedback.yaw_deg, packet_command.yaw_deg,
        track_result.target_angular_speed_rad_s, packet_command.has_target);
      const auto yaw_stats = yaw_continuity_.stats();
      debug_state.yaw_rate_smooth_dps = yaw_stats.valid ? yaw_stats.rate_smooth_dps : -1.0;
      debug_state.yaw_stall_pct = yaw_stats.stall_pct;
      debug_state.yaw_stop_rate = yaw_stats.stop_rate;
      debug_state.yaw_cmd_on_pct = yaw_stats.cmd_on_pct;
      debug_state.yaw_exec_mismatch_pct = yaw_stats.exec_mismatch_pct;
      if (packet_command.has_target && frame_index_ % 250 == 0 && yaw_stats.valid) {
        std::cout << "[yaw-cont] rate=" << yaw_stats.rate_smooth_dps << "deg/s stall="
                  << yaw_stats.stall_pct << "% stop_rate=" << yaw_stats.stop_rate
                  << "/s duty=" << yaw_stats.cmd_on_pct << "% exec_mismatch="
                  << yaw_stats.exec_mismatch_pct << "%" << std::endl;
      }
    }

    double uart_send_ms = debug_state.uart_send_ms;
    if (!v3_mode) {
      const auto uart_start = std::chrono::steady_clock::now();
      uart_->send(packet_command);
      uart_send_ms =
        std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - uart_start).count();
      debug_state.uart_send_ms = uart_send_ms;
      debug_state.transport_latency_ms = uart_->latest_latency_ms();
      populate_uart_diagnostics(debug_state, *uart_, debug_state.uart_open);
    }

    // Middle-process latency sample: TARGET (vision-sent) vs REAL (motor feedback).
    // The EC-received value (the third conceptual point) is not measurable until
    // the EC board echoes the send-timestamp back; see LatencySample for the hook.
    const double sample_t_s = std::chrono::duration<double>(timestamp.time_since_epoch()).count();
    if (!v3_mode) {
      latency_plot_.push(
        frame_index_, sample_t_s, packet_command.has_target, feedback.valid,
        packet_command.yaw_deg, packet_command.pitch_deg, feedback.yaw_deg, feedback.pitch_deg,
        debug_state.transport_latency_ms);
      if (const auto ad = uart_->latest_debug_telemetry()) {
        latency_plot_.push_yaw_ecd(
          sample_t_s, static_cast<double>(ad->yaw_encoder),
          protocol::debug_telemetry_has_yaw_setpoint(*ad),
          static_cast<double>(ad->yaw_setpoint_ecd));
      }
    }

    double draw_ms = 0.0;
    if (config_.show_window) {
      const auto draw_start = std::chrono::steady_clock::now();
      const DisplayConfig disp_cfg{
        config_.show_debug_text,
        config_.show_tx,
        config_.window_name
      };
      display::draw_overlay(frame, detections, track_result, debug_state, disp_cfg, profiler_.fps_value());
      latency_plot_.draw(frame);
      cv::imshow(config_.window_name, frame);
      draw_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - draw_start).count();
      if (cv::waitKey(1) == 'q') {
        break;
      }
    }
    debug_state.draw_ms = draw_ms;
    debug_state.loop_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - loop_start).count();

    if (trace_writer_.enabled()) {
      if (v3_mode) {
        const auto records = v3_publisher_->drain_records();
        if (records.empty()) {
          auto trace_debug = debug_state;
          clear_v3_transaction_debug(trace_debug);
          trace_writer_.write(
            FrameTrace::build(
              frame.size(), timestamp, detections, packet_command, track_result, trace_debug));
        } else {
          for (const auto & record : records) {
            auto trace_debug = debug_state;
            populate_v3_debug(trace_debug, record);
            trace_writer_.write(
              FrameTrace::build(
                frame.size(), timestamp, detections, packet_command, track_result, trace_debug));
          }
        }
      } else {
        trace_writer_.write(
          FrameTrace::build(
            frame.size(), timestamp, detections, packet_command, track_result, debug_state));
      }
    } else if (v3_mode) {
      v3_publisher_->drain_records();
    }

    const FrameTimings timings{
      detector_total_ms, detector_pre_ms, detector_forward_ms, detector_post_ms,
      track_ms, uart_send_ms, draw_ms,
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - loop_start).count()
    };
    profiler_.accumulate(timings);
    profiler_.report_if_needed(config_.profile_timing, config_.profile_interval);
  }

  if (v3_publisher_) {
    // Stop TX first, then freeze RX. The no-TX final audit record observes
    // packets that arrived during publisher shutdown, and the marker reads
    // the same immutable receive counters.
    v3_publisher_->stop();
    gimbal_v3_->stop_reader();
    const auto tail_records = v3_publisher_->stop_and_drain_records();
    if (trace_writer_.enabled()) {
      const cv::Size no_frame;
      const std::vector<vision::Detection2D> no_detections;
      const protocol::AimPacketCommand no_packet;
      const tracking::TrackResult no_track;
      for (const auto & record : tail_records) {
        DebugFrameState tail_debug;
        tail_debug.frame_id = frame_index_;
        tail_debug.status = "SHUTDOWN";
        populate_v3_debug(tail_debug, record);
        trace_writer_.write(
          FrameTrace::build(
            no_frame, std::chrono::steady_clock::now(), no_detections,
            no_packet, no_track, tail_debug));
      }
    }
  }
  if (v3_publisher_ && trace_writer_.enabled()) {
    const auto final_counters = gimbal_v3_->counters();
    trace_writer_.write_completion_marker(final_counters);
  }
  trace_writer_.flush();
  session_recorder_.flush();
  return 0;
}

}  // namespace app
}  // namespace sf2
