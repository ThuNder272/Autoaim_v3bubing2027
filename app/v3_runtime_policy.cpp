#include "app/runtime.hpp"

#include "gimbal_v3_lite_wire.h"

namespace sf2::app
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
  const io::GimbalV3LiteRuntimeLink & link,
  const std::uint32_t frame_vision_time_us) const
{
  return link.clock_sync_valid() ? link.pose_at(frame_vision_time_us) : std::nullopt;
}

std::uint32_t V3RuntimePolicy::reference_vision_time_us(
  const tracking::TrackResult & result, const std::uint32_t frame_vision_time_us)
{
  return result.absolute_reference && result.absolute_reference_vision_time_us ?
    *result.absolute_reference_vision_time_us : frame_vision_time_us;
}

bool V3RuntimePolicy::fire_allowed(
  const protocol::GimbalState & state, const protocol::GimbalReference & reference,
  const bool state_fresh, const bool clock_sync_valid) const
{
  constexpr std::uint16_t unsafe_flags =
    GIMBAL_V3_LITE_STATUS_WATCHDOG_HOLD |
    GIMBAL_V3_LITE_STATUS_MECHANICAL_LIMIT |
    GIMBAL_V3_LITE_STATUS_REFERENCE_TIME_FAULT;
  return state_fresh && clock_sync_valid && reference.time_sync_valid &&
         reference.target_valid && state.pose_epoch == reference.pose_epoch &&
         state.command_age_ms <= state_timeout_ms_ && state.attitude_valid &&
         (state.status_flags & GIMBAL_V3_LITE_STATUS_IMU_VALID) != 0u &&
         (state.status_flags & GIMBAL_V3_LITE_STATUS_ZERO_READY) != 0u &&
         (state.status_flags & GIMBAL_V3_LITE_STATUS_AUTO_ENABLED) != 0u &&
         state.control_mode == GIMBAL_V3_LITE_MODE_TRACK &&
         (state.status_flags & unsafe_flags) == 0u;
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

}  // namespace sf2::app
