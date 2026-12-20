#include "tracking/fire_controller.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "gimbal_v3_lite_wire.h"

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
  stable_frames_ = std::max(1, read_fire_int(yaml, "stable_frames", 3));
  const double max_gimbal_rate_dps =
    std::max(0.0, read_fire_double(yaml, "max_gimbal_rate_dps", 10.0));
  yaw_tolerance_rad_ =
    std::max(0.0, read_fire_double(yaml, "yaw_tolerance_deg", 1.0)) * kRadPerDeg;
  yaw_tolerance_m_ =
    std::max(0.0, read_fire_double(yaml, "yaw_tolerance_m", 0.0));
  tolerance_max_distance_m_ =
    std::max(0.5, read_fire_double(yaml, "tolerance_max_distance_m", 5.0));
  pitch_tolerance_rad_ =
    std::max(0.0, read_fire_double(yaml, "pitch_tolerance_deg", 1.0)) * kRadPerDeg;
  max_gimbal_rate_rad_s_ = max_gimbal_rate_dps * kRadPerDeg;
  if (yaml["serial"] && yaml["serial"]["state_timeout_ms"]) {
    v3_state_timeout_ms_ = static_cast<std::uint16_t>(
      std::clamp(yaml["serial"]["state_timeout_ms"].as<int>(), 0, 65535));
  }
}

namespace
{
constexpr std::uint16_t kV3UnsafeFlags =
  GIMBAL_V3_LITE_STATUS_WATCHDOG_HOLD |
  GIMBAL_V3_LITE_STATUS_MECHANICAL_LIMIT |
  GIMBAL_V3_LITE_STATUS_REFERENCE_TIME_FAULT;
}

double FireController::effective_yaw_tolerance_rad(
  const std::optional<double> target_distance_m) const
{
  if (
    yaw_tolerance_m_ > 0.0 && target_distance_m.has_value() &&
    std::isfinite(*target_distance_m) && *target_distance_m > 0.05)
  {
    const double clamped_distance_m =
      std::clamp(*target_distance_m, 0.5, tolerance_max_distance_m_);
    return std::atan2(yaw_tolerance_m_, clamped_distance_m);
  }
  return yaw_tolerance_rad_;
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
    state.last_command_sequence == *input.command_sequence;
  return reference.target_valid && input.clock_sync_valid && reference.time_sync_valid &&
         receive_time_valid && same_target && same_epoch && exact_command_ack &&
         reference.pose_epoch == state.pose_epoch &&
         state.attitude_valid &&
         (state.status_flags & GIMBAL_V3_LITE_STATUS_IMU_VALID) != 0u &&
         (state.status_flags & GIMBAL_V3_LITE_STATUS_ZERO_READY) != 0u &&
         (state.status_flags & GIMBAL_V3_LITE_STATUS_AUTO_ENABLED) != 0u &&
         state.command_age_ms <= v3_state_timeout_ms_ &&
         state.control_mode == GIMBAL_V3_LITE_MODE_TRACK &&
         (state.status_flags & kV3UnsafeFlags) == 0u &&
         std::abs(yaw_error) <= effective_yaw_tolerance_rad(input.target_distance_m) &&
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
    input.state->last_command_sequence != *input.command_sequence)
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
    (input.state->status_flags & GIMBAL_V3_LITE_STATUS_IMU_VALID) == 0u ||
    (input.state->status_flags & GIMBAL_V3_LITE_STATUS_ZERO_READY) == 0u ||
    (input.state->status_flags & GIMBAL_V3_LITE_STATUS_AUTO_ENABLED) == 0u)
  {
    reset("attitude_invalid");
  } else if (input.state->command_age_ms > v3_state_timeout_ms_) {
    reset("command_stale");
  } else if (input.state->control_mode != GIMBAL_V3_LITE_MODE_TRACK) {
    reset("control_mode");
  } else if ((input.state->status_flags & kV3UnsafeFlags) != 0u) {
    reset("ec_fault");
  } else if (
    std::abs(decision.yaw_error_rad) > effective_yaw_tolerance_rad(input.target_distance_m) ||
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

}  // namespace tracking
}  // namespace sf2
