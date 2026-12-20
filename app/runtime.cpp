#include "app/runtime.hpp"

#include "app/display.hpp"
#include "app/profiler.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace sf2
{
namespace app
{

Runtime::Runtime(const std::string & config_path, const std::string & enemy_color_override)
:   config_path_(config_path),
  config_(load_config(config_path)),
  camera_(config_path),
  gimbal_v3_(std::make_unique<io::GimbalV3LiteRuntimeLink>(
      config_.serial_port, config_.serial_baud, config_.invert_yaw)),
  v3_policy_(config_.v3_control_enable, config_.v3_state_timeout_ms),
  detector_(config_path, enemy_color_override),
  bridge_(config_path, enemy_color_override),
  v3_tracking_session_(bridge_),
  fire_controller_(config_path),
  trace_writer_(config_path),
  session_recorder_(config_path),
  latency_plot_(config_.latency_viz),
  detection_broadcaster_(config_path)
{
  if (gimbal_v3_) {
    v3_publisher_ = std::make_unique<V3CommandPublisher>(
      *gimbal_v3_, fire_controller_, config_.v3_control_enable,
      std::chrono::milliseconds(10), true,
      std::chrono::milliseconds(config_.v3_state_timeout_ms),
      std::chrono::milliseconds(100), std::function<void()>{}, 128,
      std::chrono::milliseconds(config_.v3_aim_grace_timeout_ms));
    v3_publisher_->set_aim_slew_limits(
      config_.v3_aim_slew_pitch_dps, config_.v3_aim_slew_yaw_dps);
    v3_publisher_->set_aim_pitch_limits(
      config_.v3_aim_pitch_min_deg, config_.v3_aim_pitch_max_deg);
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
  cfg.invert_yaw =
    yaml["runtime"] && yaml["runtime"]["invert_yaw"] ?
    yaml["runtime"]["invert_yaw"].as<bool>() : false;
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
  if (yaml["serial"]["aim_grace_timeout_ms"]) {
    cfg.v3_aim_grace_timeout_ms = static_cast<std::uint16_t>(
      std::clamp(yaml["serial"]["aim_grace_timeout_ms"].as<int>(), 0, 65535));
  }
  if (yaml["serial"]["aim_slew_pitch_dps"]) {
    cfg.v3_aim_slew_pitch_dps = std::max(0.0, yaml["serial"]["aim_slew_pitch_dps"].as<double>());
  }
  if (yaml["serial"]["aim_slew_yaw_dps"]) {
    cfg.v3_aim_slew_yaw_dps = std::max(0.0, yaml["serial"]["aim_slew_yaw_dps"].as<double>());
  }
  if (yaml["serial"]["aim_pitch_min_deg"]) {
    cfg.v3_aim_pitch_min_deg = yaml["serial"]["aim_pitch_min_deg"].as<double>();
  }
  if (yaml["serial"]["aim_pitch_max_deg"]) {
    cfg.v3_aim_pitch_max_deg = yaml["serial"]["aim_pitch_max_deg"].as<double>();
  }
  if (!(cfg.v3_aim_pitch_min_deg < cfg.v3_aim_pitch_max_deg)) {
    throw std::runtime_error("serial.aim_pitch_min_deg must be < serial.aim_pitch_max_deg");
  }
  if (yaml["serial"]["fixed_bullet_speed"]) {
    cfg.fixed_bullet_speed_m_s = yaml["serial"]["fixed_bullet_speed"].as<double>();
  }
  if (yaml["detector"] && yaml["detector"]["enemy_color"]) {
    cfg.enemy_color = yaml["detector"]["enemy_color"].as<std::string>();
  }
  if (
    cfg.serial_protocol == tracking::config::SerialProtocol::absolute_inertial_v3_lite_v1 &&
    cfg.serial_port.empty())
  {
    throw std::runtime_error("absolute_inertial_v3_lite_v1 requires serial.port");
  }
  if (yaml["auto_aim"] && yaml["auto_aim"]["enabled"] && !yaml["auto_aim"]["enabled"].as<bool>()) {
    throw std::runtime_error("current runtime requires auto_aim.enabled to be true");
  }
  cfg.show_window = yaml["runtime"]["show_window"] ? yaml["runtime"]["show_window"].as<bool>() : true;
  cfg.window_name = yaml["runtime"]["window_name"] ? yaml["runtime"]["window_name"].as<std::string>() : "specific_fire_2_cpp";
  cfg.window_scale = yaml["runtime"]["window_scale"] ? yaml["runtime"]["window_scale"].as<double>() : 2.0;
  if (cfg.window_scale < 0.5) {
    cfg.window_scale = 0.5;
  }
  if (cfg.window_scale > 4.0) {
    cfg.window_scale = 4.0;
  }
  cfg.max_frames = yaml["runtime"]["max_frames"] ? yaml["runtime"]["max_frames"].as<int>() : 0;
  cfg.display_stride = yaml["runtime"]["display_stride"] ? yaml["runtime"]["display_stride"].as<int>() : 1;
  if (cfg.display_stride < 1) {
    cfg.display_stride = 1;
  }
  cfg.show_tx = yaml["runtime"]["show_tx"] ? yaml["runtime"]["show_tx"].as<bool>() : true;
  cfg.show_debug_text = yaml["runtime"]["show_debug_text"] ? yaml["runtime"]["show_debug_text"].as<bool>() : true;
  cfg.show_model_plates = yaml["runtime"]["show_model_plates"] ? yaml["runtime"]["show_model_plates"].as<bool>() : false;
  cfg.profile_timing = yaml["runtime"]["profile_timing"] ? yaml["runtime"]["profile_timing"].as<bool>() : false;
  cfg.profile_interval = yaml["runtime"]["profile_interval"] ? yaml["runtime"]["profile_interval"].as<int>() : 60;
  cfg.lost_threshold =
    yaml["aim"] && yaml["aim"]["lost_threshold"] ?
    yaml["aim"]["lost_threshold"].as<int>() : 5;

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
    cv::namedWindow(config_.window_name, cv::WINDOW_NORMAL);
  }

  const auto read_v3_context = [&] {
    V3FrameContext context;
    const auto generation_before = gimbal_v3_->clock_sync_generation();
    context.state = gimbal_v3_->latest_tracking_sample();
    context.clock_sync_valid = gimbal_v3_->clock_sync_valid();
    context.clock_generation = gimbal_v3_->clock_sync_generation();
    context.now = std::chrono::steady_clock::now();
    context.state_timeout = std::chrono::milliseconds(config_.v3_state_timeout_ms);
    if (generation_before != context.clock_generation) {
      context.clock_sync_valid = false;
      context.state.reset();
    }
    if (v3_tracking_session_.observe(context)) v3_publisher_->clear();
    return context;
  };

  struct PendingAsyncFrame
  {
    cv::Mat frame;
    std::chrono::steady_clock::time_point timestamp {};
    std::uint64_t frame_id = 0;
    V3FrameContext capture_context {};
    vision::YoloDetector::AsyncTicket ticket {};
  };
  std::optional<PendingAsyncFrame> pending_async;
  const bool use_async_detector = detector_.supports_async();

  while (true) {
    if (config_.max_frames > 0 && frame_index_ >= static_cast<std::uint64_t>(config_.max_frames)) {
      break;
    }

    const auto loop_start = std::chrono::steady_clock::now();
    // Capture generation/epoch before acquisition; inference cannot relabel an
    // image collected under an older clock mapping as a new observation.
    auto capture_context = read_v3_context();
    cv::Mat frame;
    std::chrono::steady_clock::time_point timestamp;
    if (!camera_.read(frame, timestamp)) {
      continue;
    }
    profiler_.tick_fps();
    ++frame_index_;
    session_recorder_.write_frame(frame_index_, timestamp, frame);
    auto capture_frame_id = frame_index_;
    auto capture_timestamp = timestamp;
    std::vector<vision::Detection2D> detections;
    if (use_async_detector) {
      auto ticket = detector_.submit_async(frame);
      if (pending_async.has_value()) {
        PendingAsyncFrame current = std::move(*pending_async);
        pending_async = PendingAsyncFrame{
          frame, timestamp, capture_frame_id, capture_context, std::move(ticket)};
        frame = std::move(current.frame);
        timestamp = current.timestamp;
        capture_frame_id = current.frame_id;
        capture_timestamp = current.timestamp;
        capture_context = current.capture_context;
        detections = detector_.wait_async(current.ticket);
      } else if (
        config_.max_frames <= 0 ||
        frame_index_ < static_cast<std::uint64_t>(config_.max_frames))
      {
        pending_async = PendingAsyncFrame{
          frame, timestamp, capture_frame_id, capture_context, std::move(ticket)};
        continue;
      } else {
        detections = detector_.wait_async(ticket);
      }
    } else {
      detections = detector_.detect(frame);
    }

    auto source_frame_id = capture_frame_id;
    std::optional<io::GimbalV3Pose> v3_pose;
    std::optional<io::GimbalV3StateSample> v3_state_sample;
    std::optional<protocol::GimbalState> v3_state;
    bool v3_state_fresh = false;
    bool v3_clock_sync_valid = false;
    bool v3_pose_usable = false;
    auto frame_vision_time_us = static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(timestamp.time_since_epoch()).count());
    double bullet_speed_m_s = config_.fixed_bullet_speed_m_s;

    auto detector_total_ms = detector_.last_total_ms();
    auto detector_pre_ms = detector_.last_preprocess_ms();
    auto detector_forward_ms = detector_.last_forward_ms();
    auto detector_post_ms = detector_.last_postprocess_ms();

    const auto track_start = std::chrono::steady_clock::now();
    tracking::TrackResult track_result;
    std::optional<V3MatchedFrame> matched_source;
    V3FrameContext v3_context;
    {
      v3_context = read_v3_context();
      v3_tracking_session_.enqueue(
        {frame, detections, capture_frame_id, capture_timestamp, capture_context.clock_generation,
          capture_context.clock_sync_valid && V3TrackingSession::usable_state(capture_context)
            ? std::optional<std::uint16_t>(capture_context.state->state.pose_epoch) : std::nullopt,
          {detector_total_ms, detector_pre_ms, detector_forward_ms, detector_post_ms}}, v3_context);
      auto update = v3_tracking_session_.process(v3_context,
        [&](std::uint32_t query) { return v3_policy_.frame_pose(*gimbal_v3_, query); },
        read_v3_context, [&](std::uint32_t query) { return gimbal_v3_->ec_time_for(query); },
        bullet_speed_m_s, !camera_.opened_from_file());
      v3_context = read_v3_context();
      if (update.source && !v3_tracking_session_.current(*update.source, v3_context)) {
        update = {};
        update.track.aim_block_reason = "v3_pose_unavailable";
      }
      track_result = std::move(update.track);
      matched_source = std::move(update.source);
      v3_pose_usable = matched_source.has_value();
      if (matched_source) {
        const auto & source = matched_source->frame;
        frame = source.image;
        detections = source.detections;
        timestamp = source.timestamp;
        source_frame_id = source.frame_id;
        v3_pose = matched_source->pose;
        frame_vision_time_us = v3_pose->vision_time_us;
        detector_total_ms = source.detector_timings.detector_total_ms;
        detector_pre_ms = source.detector_timings.detector_pre_ms;
        detector_forward_ms = source.detector_timings.detector_forward_ms;
        detector_post_ms = source.detector_timings.detector_post_ms;
      } else {
        // Pose matching hiccupped. While the pose stream itself stays fresh
        // and valid, keep the last aim under the grace window instead of
        // revoking it; a dead pose stream still hard-clears.
        if (V3TrackingSession::usable_state(v3_context)) {
          v3_publisher_->hold_last_aim();
        } else {
          // Revoke both the executable snapshot and prior fire readiness now.
          v3_publisher_->clear();
        }
      }
      v3_state_sample = v3_context.state;
      if (v3_state_sample) v3_state = v3_state_sample->state;
      v3_state_fresh = V3TrackingSession::usable_state(v3_context);
      v3_clock_sync_valid = v3_context.clock_sync_valid;
      if (v3_state && v3_state->bullet_speed_m_s > 0) bullet_speed_m_s = v3_state->bullet_speed_m_s;
    }
    const auto track_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - track_start).count();

    DebugFrameState debug_state {};
    debug_state.frame_id = source_frame_id;
    debug_state.detection_count = static_cast<int>(detections.size());
    debug_state.status =
      track_result.absolute_reference.has_value() ? "TRACKING" : "NO_TARGET";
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
    debug_state.selected_observation_world_x = track_result.selected_observation_world_x;
    debug_state.selected_observation_world_y = track_result.selected_observation_world_y;
    debug_state.selected_observation_world_z = track_result.selected_observation_world_z;
    debug_state.ekf_z = track_result.ekf_z;
    debug_state.ekf_vz = track_result.ekf_vz;
    debug_state.aim_distance_m = track_result.aim_distance_m;
    debug_state.aim_pitch_drop_rad = track_result.aim_pitch_drop_rad;
    debug_state.uart_open = true;
    debug_state.feedback_valid = v3_state.has_value();
    debug_state.feedback_mode = v3_state ? v3_state->control_mode : 0;
    debug_state.feedback_shoot = false;
    debug_state.feedback_yaw_deg =
      v3_state ? v3_state->yaw_rad * 180.0 / std::numbers::pi : 0.0;
    debug_state.feedback_pitch_deg =
      v3_state ? -v3_state->pitch_down_rad * 180.0 / std::numbers::pi : 0.0;
    debug_state.feedback_yaw_rate_dps =
      v3_state ? v3_state->yaw_rate_rad_s * 180.0 / std::numbers::pi : 0.0;
    debug_state.feedback_pitch_rate_dps =
      v3_state ? -v3_state->pitch_down_rate_rad_s * 180.0 / std::numbers::pi : 0.0;
    debug_state.bullet_speed_mps = bullet_speed_m_s;
    debug_state.fps_estimate = profiler_.fps_value();
    debug_state.ec_feedback_fresh = v3_pose_usable;
    debug_state.pose_query_time_offset_ms = 0.0;
    debug_state.detector_total_ms = detector_total_ms;
    debug_state.detector_pre_ms = detector_pre_ms;
    debug_state.detector_forward_ms = detector_forward_ms;
    debug_state.detector_post_ms = detector_post_ms;
    debug_state.track_ms = track_ms;
    if (v3_pose_usable) {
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
    {
      // Recheck after tracking and diagnostic preparation, immediately before
      // publication. The publisher still performs its own transaction checks.
      v3_context = read_v3_context();
      v3_state = v3_context.state ?
        std::optional<protocol::GimbalState>(v3_context.state->state) : std::nullopt;
      v3_state_fresh = V3TrackingSession::usable_state(v3_context);
      v3_clock_sync_valid = v3_context.clock_sync_valid;
      v3_pose_usable = matched_source && v3_tracking_session_.current(*matched_source, v3_context);
      if (!v3_pose_usable) {
        if (V3TrackingSession::usable_state(v3_context)) {
          v3_publisher_->hold_last_aim();
        } else {
          v3_publisher_->clear();
        }
        if (matched_source) {
          track_result = {};
          track_result.aim_block_reason = "v3_pose_unavailable";
        }
        debug_state.aim_valid = false;
        debug_state.preview_available = false;
        debug_state.aim_block_reason = track_result.aim_block_reason;
      }
      std::optional<protocol::GimbalReference> desired_reference;
      bool pose_grace_hold = false;
      if (v3_pose_usable && track_result.absolute_reference.has_value()) {
        desired_reference = *track_result.absolute_reference;
      } else if (
        v3_state.has_value() && v3_state_fresh && v3_clock_sync_valid &&
        v3_state->attitude_valid)
      {
        if (v3_pose_usable) {
          // 跟踪器闪断(检测模糊)但姿态流健康:grace 窗内保持上一份瞄准参考,
          // 不降级为"当前姿态保持"。降级会让参考在瞄准角与当前姿态间以
          // ~10Hz 方波切换(2026-10-28 02:20 实测 tv 翻转 11.6次/s,pitch
          // 参考 std 3.5~8°,电控忠实执行→云台拍动→模糊→更多闪断,自持)。
          pose_grace_hold = true;
          debug_state.status = "TRACK_GRACE";
        } else {
          // Pose stream healthy, frame pose not: hold the last aim for the
          // grace window (FIRE stays low) rather than yanking the reference
          // back to the current attitude.
          pose_grace_hold = true;
          debug_state.status = "POSE_GRACE";
        }
      } else {
        debug_state.status = "NO_POSE";
      }
      if (desired_reference) {
        desired_reference->control_enable = true;
        desired_reference->fire_request = desired_reference->target_valid;
        v3_publisher_->update(
          {*desired_reference,
            V3RuntimePolicy::reference_vision_time_us(track_result, frame_vision_time_us),
            desired_reference->target_valid ? track_result.aim_command_armor_id : -1,
            desired_reference->target_valid ? track_result.absolute_aim_point : std::nullopt,
            v3_context.clock_generation,
            desired_reference->target_valid &&
              (track_result.aim_source == "predicted" || track_result.fire_inhibited)});
        debug_state.has_target = desired_reference->target_valid;
        debug_state.yaw_deg = desired_reference->yaw_rad * 180.0 / std::numbers::pi;
        debug_state.pitch_deg = std::clamp(
          -desired_reference->pitch_down_rad * 180.0 / std::numbers::pi,
          config_.v3_aim_pitch_min_deg, config_.v3_aim_pitch_max_deg);
      } else if (pose_grace_hold) {
        v3_publisher_->hold_last_aim();
      } else {
        v3_publisher_->clear();
      }
      const auto publish_record = v3_publisher_->latest_record();
      fire_decision = publish_record.fire_decision;
      populate_v3_debug(debug_state, publish_record);
    }
    {
      const auto v3_counters = gimbal_v3_->counters();
      debug_state.uart_rx_bytes = v3_counters.rx_bytes;
      debug_state.uart_tx_ok = v3_counters.reference_frames;
      debug_state.v3_link_state_frames_total = v3_counters.state_frames;
      debug_state.v3_link_telemetry_frames_total = v3_counters.telemetry_frames;
      debug_state.v3_link_crc_errors_total = v3_counters.parser_crc_errors;
      debug_state.v3_link_decode_invalid_state_frames_total =
        v3_counters.decode_invalid_state_frames;
      debug_state.v3_link_invalid_quaternion_frames_total =
        v3_counters.invalid_quaternion_frames;
      debug_state.v3_clock_sync_valid = gimbal_v3_->clock_sync_valid();
      if (!v3_pose_usable) {
        if (const auto sample = gimbal_v3_->latest_tracking_sample()) {
          debug_state.pose_source = "v3_state";
          debug_state.pose_lookup_mode = "unsynced";
          debug_state.pose_has_quaternion = true;
          debug_state.pose_yaw_deg = sample->state.yaw_rad * 180.0 / std::numbers::pi;
          debug_state.pose_pitch_deg =
            -sample->state.pitch_down_rad * 180.0 / std::numbers::pi;
        }
      }
    }
    debug_state.fire_state = tracking::FireController::state_name(fire_decision.state);
    debug_state.fire_block_reason = fire_decision.block_reason;
    debug_state.fire_enabled = fire_decision.enabled;
    debug_state.fire_yaw_error_deg = fire_decision.yaw_error_deg;
    debug_state.fire_pitch_error_deg = fire_decision.pitch_error_deg;
    debug_state.fire_stable_count = fire_decision.stable_count;

    detection_broadcaster_.publish(
      source_frame_id,
      static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(timestamp.time_since_epoch())
          .count()),
      frame.cols, frame.rows, detections, config_.enemy_color, debug_state.status,
      profiler_.fps_value());

    const double uart_send_ms = debug_state.uart_send_ms;
    const double sample_t_s = std::chrono::duration<double>(timestamp.time_since_epoch()).count();
    latency_plot_.push(
      frame_index_, sample_t_s, debug_state.has_target, debug_state.feedback_valid,
      debug_state.yaw_deg, debug_state.pitch_deg,
      debug_state.pose_yaw_deg, debug_state.pose_pitch_deg,
      debug_state.transport_latency_ms);

    double draw_ms = 0.0;
    const bool render_this_frame =
      config_.display_stride <= 1 ||
      ((source_frame_id - 1) % static_cast<std::uint64_t>(config_.display_stride) == 0);
    if (config_.show_window && render_this_frame) {
      const auto draw_start = std::chrono::steady_clock::now();
      const DisplayConfig disp_cfg{
        config_.show_debug_text,
        config_.show_tx,
        config_.show_model_plates,
        config_.window_name
      };
      display::draw_overlay(frame, detections, track_result, debug_state, disp_cfg, profiler_.fps_value());
      latency_plot_.draw(frame);
      static bool display_window_sized = false;
      if (!display_window_sized) {
        const int win_w = std::max(
          1, static_cast<int>(std::lround(static_cast<double>(frame.cols) * config_.window_scale)));
        const int win_h = std::max(
          1, static_cast<int>(std::lround(static_cast<double>(frame.rows) * config_.window_scale)));
        cv::resizeWindow(config_.window_name, win_w, win_h);
        display_window_sized = true;
      }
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
      const auto records = v3_publisher_->drain_records();
      if (records.empty()) {
        auto trace_debug = debug_state;
        clear_v3_transaction_debug(trace_debug);
        trace_writer_.write(
          FrameTrace::build(
            frame.size(), timestamp, detections, track_result, trace_debug));
      } else {
        for (const auto & record : records) {
          auto trace_debug = debug_state;
          populate_v3_debug(trace_debug, record);
          trace_writer_.write(
            FrameTrace::build(
              frame.size(), timestamp, detections, track_result, trace_debug));
        }
      }
    } else {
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

  if (pending_async.has_value()) {
    (void)detector_.wait_async(pending_async->ticket);
    pending_async.reset();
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
      const tracking::TrackResult no_track;
      for (const auto & record : tail_records) {
        DebugFrameState tail_debug;
        tail_debug.frame_id = frame_index_;
        tail_debug.status = "SHUTDOWN";
        populate_v3_debug(tail_debug, record);
        trace_writer_.write(
          FrameTrace::build(
            no_frame, std::chrono::steady_clock::now(), no_detections,
            no_track, tail_debug));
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
