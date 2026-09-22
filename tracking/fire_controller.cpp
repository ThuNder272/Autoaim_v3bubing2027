#include "tracking/fire_controller.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "gimbal_v3_wire.h"

namespace sf2
{
namespace tracking
{

namespace
{
double read_fire_double(
  const YAML::Node & root, const std::string & key, const double fallback)
{
  if (root["fire"] && root["fire"][key]) {
    return root["fire"][key].as<double>();
  }
  return fallback;
}

int read_fire_int(const YAML::Node & root, const std::string & key, const int fallback)
{
  if (root["fire"] && root["fire"][key]) {
    return root["fire"][key].as<int>();
  }
  return fallback;
}

bool read_fire_bool(const YAML::Node & root, const std::string & key, const bool fallback)
{
  if (root["fire"] && root["fire"][key]) {
    return root["fire"][key].as<bool>();
  }
  return fallback;
}
}  // namespace

FireController::FireController(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  constexpr double kRadPerDeg = std::numbers::pi / 180.0;
  enabled_ = read_fire_bool(yaml, "enabled", false);
  require_fresh_feedback_ = read_fire_bool(yaml, "require_fresh_feedback", true);
  stable_frames_ = std::max(1, read_fire_int(yaml, "stable_frames", 3));
  on_target_max_cmd_deg_ = std::max(0.0, read_fire_double(yaml, "on_target_max_cmd_deg", 1.0));
  max_gimbal_rate_dps_ =
    std::max(0.0, read_fire_double(yaml, "max_gimbal_rate_dps", 10.0));
  max_command_step_yaw_deg_ =
    std::max(0.0, read_fire_double(yaml, "max_command_step_yaw_deg", 1.5));
  max_command_step_pitch_deg_ =
    std::max(0.0, read_fire_double(yaml, "max_command_step_pitch_deg", 1.0));
  max_pnp_error_ = std::max(0.0, read_fire_double(yaml, "max_pnp_error", 1.0));
  yaw_tolerance_rad_ =
    std::max(0.0, read_fire_double(yaml, "yaw_tolerance_deg", 1.0)) * kRadPerDeg;
  pitch_tolerance_rad_ =
    std::max(0.0, read_fire_double(yaml, "pitch_tolerance_deg", 1.0)) * kRadPerDeg;
  max_gimbal_rate_rad_s_ = max_gimbal_rate_dps_ * kRadPerDeg;
  if (yaml["serial"] && yaml["serial"]["state_timeout_ms"]) {
    v3_state_timeout_ms_ = static_cast<std::uint16_t>(
      std::clamp(yaml["serial"]["state_timeout_ms"].as<int>(), 0, 65535));
  }
}

FireDecision FireController::decide(
  const TrackResult & track_result, const protocol::AimPacketCommand & packet_command,
  const io::Feedback & feedback, const bool feedback_fresh, const bool simulate_feedback,
  const bool hold_active)
{
  FireDecision decision;
  decision.enabled = enabled_;

  const bool feedback_ready = simulate_feedback || feedback_fresh;
  // 指令是相对修正量(像素偏差×增益),反馈是绝对编码角;旧实现直接相减,
  // 误差≈|云台绝对朝向|,真机上永远超差(gimbal_error 死锁)。err 现在只作
  // 展示:剩余相对修正量,对准时应≈0。
  decision.yaw_error_deg = packet_command.yaw_deg;
  decision.pitch_error_deg = packet_command.pitch_deg;
  decision.center_delta_px = track_result.aim_center_delta_px;
  decision.gimbal_rate_dps =
    std::max(std::abs(feedback.yaw_rate_dps), std::abs(feedback.pitch_rate_dps));

  const bool no_target = !packet_command.has_target || track_result.targets.empty();
  const bool tracker_not_tracking = track_result.tracker_state != "tracking";
  const bool aim_invalid = !track_result.aim_valid;

  if (!enabled_) {
    stable_count_ = 0;
    decision.block_reason = "disabled";
  } else if (hold_active) {
    stable_count_ = 0;
    decision.block_reason = "hold";
  } else if (no_target) {
    stable_count_ = 0;
    decision.block_reason = "no_target";
  } else if (tracker_not_tracking) {
    stable_count_ = 0;
    decision.block_reason = "tracker_not_tracking";
  } else if (track_result.aim_source != "current") {
    stable_count_ = 0;
    decision.state = FireState::tracking;
    decision.block_reason = "aim_not_current";
  } else if (aim_invalid) {
    stable_count_ = 0;
    decision.block_reason = "aim_invalid";
  } else {
    const bool aim_tracker_match =
      track_result.aim_selected_armor_id >= 0 && track_result.tracker_confirmed_armor_id >= 0 &&
      track_result.aim_selected_armor_id == track_result.tracker_confirmed_armor_id;
    const bool pnp_present = track_result.selected_observation_available;
    const bool pnp_ok =
      pnp_present && track_result.selected_observation_pnp_valid &&
      track_result.selected_observation_pnp_error <= max_pnp_error_;
    const bool feedback_gate_ok = !require_fresh_feedback_ || feedback_ready;
    const bool cmd_jump_ok =
      !have_last_command_ ||
      (std::abs(angle_diff_deg(packet_command.yaw_deg, last_command_.yaw_deg)) <=
         max_command_step_yaw_deg_ &&
       std::abs(angle_diff_deg(packet_command.pitch_deg, last_command_.pitch_deg)) <=
         max_command_step_pitch_deg_);
    // 「已压靶」:剩余修正指令足够小(对准且静止时指令≈0;被软限位顶住或
    // 拉入未完成时指令恒非零,正确拦截)。aim_center_delta_px 的参考点是上
    // 一帧位置,不能用作此判据。云台角速度足够小(没有在甩);反馈不新鲜时
    // 速率不可信,跳过速率门,由 feedback_gate 单独兜底。
    const bool on_target_ok =
      std::abs(packet_command.yaw_deg) <= on_target_max_cmd_deg_ &&
      std::abs(packet_command.pitch_deg) <= on_target_max_cmd_deg_;
    const bool gimbal_settled_ok =
      !feedback_ready ||
      (std::abs(feedback.yaw_rate_dps) <= max_gimbal_rate_dps_ &&
       std::abs(feedback.pitch_rate_dps) <= max_gimbal_rate_dps_);

    const bool stable_ready =
      aim_tracker_match && pnp_present && pnp_ok && feedback_gate_ok && cmd_jump_ok &&
      on_target_ok && gimbal_settled_ok;
    stable_count_ = stable_ready ? (stable_count_ + 1) : 0;

    if (!aim_tracker_match) {
      decision.state = FireState::tracking;
      decision.block_reason = "aim_tracker_mismatch";
    } else if (!pnp_present) {
      decision.state = FireState::tracking;
      decision.block_reason = "pnp_missing";
    } else if (!pnp_ok) {
      decision.state = FireState::tracking;
      decision.block_reason = "pnp_bad";
    } else if (!feedback_gate_ok) {
      decision.state = FireState::tracking;
      decision.block_reason = "feedback_stale";
    } else if (!cmd_jump_ok) {
      decision.state = FireState::tracking;
      decision.block_reason = "cmd_jump";
    } else if (!on_target_ok) {
      decision.state = FireState::tracking;
      decision.block_reason = "cmd_active";
    } else if (!gimbal_settled_ok) {
      decision.state = FireState::tracking;
      decision.block_reason = "gimbal_moving";
    } else if (stable_count_ < stable_frames_) {
      decision.state = FireState::tracking;
      decision.block_reason = "stable_frames";
    } else {
      decision.state = FireState::shoot_now;
      decision.fire = true;
      decision.block_reason = "ready";
    }
  }

  decision.stable_count = stable_count_;
  if (decision.state == FireState::idle && decision.block_reason != "disabled" &&
      decision.block_reason != "hold" && decision.block_reason != "no_target" &&
      decision.block_reason != "tracker_not_tracking" && decision.block_reason != "aim_invalid") {
    decision.block_reason = "no_target";
  }

  last_command_ = packet_command;
  have_last_command_ = true;
  return decision;
}

namespace
{
constexpr std::uint16_t kV3ImuValid = 1u << 0;
constexpr std::uint16_t kV3UnsafeFlags =
  (1u << 4) | (1u << 5) | (1u << 6) | (1u << 8) | (1u << 9) | (1u << 10) |
  (1u << 11) | (1u << 12);
}

bool FireController::v3_fire_safe(
  const V3FireInput & input, const std::chrono::steady_clock::time_point now) const
{
  if (!enabled_ || !input.reference || !input.state || !input.state_sequence ||
      !input.command_sequence)
  {
    return false;
  }
  const auto & reference = *input.reference;
  const auto & state = *input.state;
  const bool receive_time_valid =
    input.state_received_at != std::chrono::steady_clock::time_point::min() &&
    now >= input.state_received_at &&
    now - input.state_received_at <= std::chrono::milliseconds(v3_state_timeout_ms_);
  const double yaw_error =
    std::remainder(reference.yaw_rad - state.yaw_rad, 2.0 * std::numbers::pi);
  const double pitch_error = reference.pitch_down_rad - state.pitch_down_rad;
  const bool same_target = !v3_target_id_ || *v3_target_id_ == input.target_id;
  const bool same_epoch = !v3_pose_epoch_ || *v3_pose_epoch_ == reference.pose_epoch;
  const bool exact_command_ack =
    state.last_command_sequence == *input.command_sequence &&
    state.echo_reference_time_ec_us == reference.reference_time_ec_us;
  return reference.target_valid && input.clock_sync_valid && reference.time_sync_valid &&
         receive_time_valid && same_target && same_epoch && exact_command_ack &&
         reference.pose_epoch == state.pose_epoch &&
         state.attitude_valid && (state.status_flags & kV3ImuValid) != 0u &&
         state.command_age_ms <= v3_state_timeout_ms_ &&
         state.control_mode == GIMBAL_V3_CONTROL_MODE_AUTO_TRACK &&
         (state.status_flags & kV3UnsafeFlags) == 0u &&
         std::abs(yaw_error) <= yaw_tolerance_rad_ &&
         std::abs(pitch_error) <= pitch_tolerance_rad_ &&
         std::abs(state.yaw_rate_rad_s) <= max_gimbal_rate_rad_s_ &&
         std::abs(state.pitch_down_rate_rad_s) <= max_gimbal_rate_rad_s_;
}

FireDecision FireController::decide_v3(
  const V3FireInput & input, const std::chrono::steady_clock::time_point now)
{
  FireDecision decision;
  decision.enabled = enabled_;
  if (input.reference && input.state) {
    decision.yaw_error_rad = std::remainder(
      input.reference->yaw_rad - input.state->yaw_rad, 2.0 * std::numbers::pi);
    decision.pitch_error_rad =
      input.reference->pitch_down_rad - input.state->pitch_down_rad;
    decision.yaw_error_deg = decision.yaw_error_rad * 180.0 / std::numbers::pi;
    decision.pitch_error_deg = decision.pitch_error_rad * 180.0 / std::numbers::pi;
    decision.gimbal_rate_dps =
      std::max(
        std::abs(input.state->yaw_rate_rad_s),
        std::abs(input.state->pitch_down_rate_rad_s)) *
      180.0 / std::numbers::pi;
  }

  const auto reset = [&](const char * reason) {
    reset_v3_stability();
    decision.state = FireState::tracking;
    decision.block_reason = reason;
  };

  if (!enabled_) {
    reset_v3_stability();
    decision.block_reason = "disabled";
  } else if (!input.reference_sent) {
    reset("reference_unsent");
  } else if (!input.reference) {
    reset("reference_missing");
  } else if (!input.state || !input.state_sequence) {
    reset("state_missing");
  } else if (
    !input.command_sequence ||
    input.state->last_command_sequence != *input.command_sequence ||
    input.state->echo_reference_time_ec_us != input.reference->reference_time_ec_us)
  {
    reset("command_unacknowledged");
  } else if (!input.reference->target_valid) {
    reset("no_target");
  } else if (!input.clock_sync_valid || !input.reference->time_sync_valid) {
    reset("time_unsynchronized");
  } else if (
    input.state_received_at == std::chrono::steady_clock::time_point::min() ||
    now < input.state_received_at ||
    now - input.state_received_at > std::chrono::milliseconds(v3_state_timeout_ms_))
  {
    reset("state_stale");
  } else if (input.reference->pose_epoch != input.state->pose_epoch) {
    reset("pose_epoch_mismatch");
  } else if (
    !input.state->attitude_valid ||
    (input.state->status_flags & kV3ImuValid) == 0u)
  {
    reset("attitude_invalid");
  } else if (input.state->command_age_ms > v3_state_timeout_ms_) {
    reset("command_stale");
  } else if (input.state->control_mode != GIMBAL_V3_CONTROL_MODE_AUTO_TRACK) {
    reset("control_mode");
  } else if ((input.state->status_flags & kV3UnsafeFlags) != 0u) {
    reset("ec_fault");
  } else if (
    std::abs(decision.yaw_error_rad) > yaw_tolerance_rad_ ||
    std::abs(decision.pitch_error_rad) > pitch_tolerance_rad_)
  {
    reset("position_error");
  } else if (
    std::abs(input.state->yaw_rate_rad_s) > max_gimbal_rate_rad_s_ ||
    std::abs(input.state->pitch_down_rate_rad_s) > max_gimbal_rate_rad_s_)
  {
    reset("gimbal_moving");
  } else if (v3_target_id_ && *v3_target_id_ != input.target_id) {
    reset_v3_stability();
    v3_target_id_ = input.target_id;
    v3_pose_epoch_ = input.reference->pose_epoch;
    decision.state = FireState::tracking;
    decision.block_reason = "target_switch";
  } else if (v3_pose_epoch_ && *v3_pose_epoch_ != input.reference->pose_epoch) {
    reset_v3_stability();
    v3_target_id_ = input.target_id;
    v3_pose_epoch_ = input.reference->pose_epoch;
    decision.state = FireState::tracking;
    decision.block_reason = "pose_epoch_changed";
  } else if (v3_last_state_sequence_ == input.state_sequence) {
    decision.state = FireState::tracking;
    decision.fire = v3_stable_count_ >= stable_frames_;
    decision.block_reason = decision.fire ? "ready" : "duplicate_state";
  } else if (
    v3_last_command_sequence_ == input.command_sequence &&
    v3_last_reference_time_ec_us_ == input.reference->reference_time_ec_us)
  {
    v3_last_state_sequence_ = input.state_sequence;
    decision.state = FireState::tracking;
    decision.fire = v3_stable_count_ >= stable_frames_;
    decision.block_reason = decision.fire ? "ready" : "duplicate_command_ack";
  } else {
    v3_target_id_ = input.target_id;
    v3_pose_epoch_ = input.reference->pose_epoch;
    v3_last_state_sequence_ = input.state_sequence;
    v3_last_command_sequence_ = input.command_sequence;
    v3_last_reference_time_ec_us_ = input.reference->reference_time_ec_us;
    if (v3_stable_count_ < stable_frames_) {
      ++v3_stable_count_;
    }
    decision.state = FireState::tracking;
    if (v3_stable_count_ < stable_frames_) {
      decision.block_reason = "stable_frames";
    } else {
      decision.state = FireState::shoot_now;
      decision.fire = true;
      decision.block_reason = "ready";
    }
  }

  decision.stable_count = v3_stable_count_;
  return decision;
}

void FireController::reset_v3_stability()
{
  v3_stable_count_ = 0;
  v3_last_state_sequence_.reset();
  v3_last_command_sequence_.reset();
  v3_last_reference_time_ec_us_.reset();
  v3_pose_epoch_.reset();
  v3_target_id_.reset();
}

void FireController::reset_v3()
{
  reset_v3_stability();
}

const char * FireController::state_name(const FireState state)
{
  switch (state) {
    case FireState::idle:
      return "IDLE";
    case FireState::tracking:
      return "TRACKING";
    case FireState::shoot_now:
      return "SHOOT_NOW";
  }
  return "IDLE";
}

double FireController::angle_diff_deg(const double lhs, const double rhs)
{
  double diff = lhs - rhs;
  while (diff > 180.0) {
    diff -= 360.0;
  }
  while (diff < -180.0) {
    diff += 360.0;
  }
  return diff;
}

}  // namespace tracking
}  // namespace sf2
