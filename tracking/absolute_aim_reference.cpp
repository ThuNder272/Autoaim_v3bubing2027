#include "tracking/absolute_aim_reference.hpp"

#include "tools/math_tools.hpp"

namespace sf2
{
namespace tracking
{

protocol::GimbalReference make_angle_only_reference(
  const auto_aim::AimPoint & point, std::uint16_t pose_epoch,
  std::uint32_t reference_time_ec_us, bool fire_request)
{
  protocol::GimbalReference reference;
  reference.pose_epoch = pose_epoch;
  reference.control_enable = true;
  reference.target_valid = point.valid;
  reference.fire_request = fire_request;
  reference.velocity_valid = false;
  reference.acceleration_valid = false;
  reference.time_sync_valid = true;
  reference.reference_time_ec_us = reference_time_ec_us;
  reference.yaw_rad = tools::limit_rad(point.yaw);
  reference.pitch_down_rad = -point.pitch;
  reference.yaw_rate_rad_s = 0.0;
  reference.pitch_down_rate_rad_s = 0.0;
  reference.yaw_acceleration_rad_s2 = 0.0;
  reference.pitch_down_acceleration_rad_s2 = 0.0;
  return reference;
}

}  // namespace tracking
}  // namespace sf2
