#ifndef SF2_CPP__PROTOCOL__AIM_WORLD_TYPES_HPP
#define SF2_CPP__PROTOCOL__AIM_WORLD_TYPES_HPP

#include <cstdint>

#include <Eigen/Geometry>

namespace sf2::protocol
{

// Internal AimWorld setpoint. The V3-lite transport serializes only enable,
// target/fire flags, yaw and pitch; derivatives remain estimator metadata.
struct GimbalReference
{
  std::uint16_t pose_epoch = 0;
  bool control_enable = false;
  bool target_valid = false;
  bool fire_request = false;
  bool velocity_valid = false;
  bool acceleration_valid = false;
  bool time_sync_valid = false;
  std::uint32_t reference_time_ec_us = 0;
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double pitch_down_rate_rad_s = 0.0;
  double yaw_acceleration_rad_s2 = 0.0;
  double pitch_down_acceleration_rad_s2 = 0.0;
};

// Runtime view of a V3-lite pose frame. Fields unavailable on the wire stay at
// zero and must not be used to enable firing.
struct GimbalState
{
  std::uint16_t pose_epoch = 0;
  std::uint8_t control_mode = 0;
  std::uint16_t status_flags = 0;
  bool attitude_valid = false;
  std::uint16_t last_command_sequence = 0;
  std::uint16_t command_age_ms = 0;
  // Retained for in-process diagnostics only; V3-lite does not transmit it.
  std::uint32_t echo_reference_time_ec_us = 0;
  Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
  double raw_attitude_norm = 1.0;
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double pitch_down_rate_rad_s = 0.0;
  double bullet_speed_m_s = 0.0;
};

// Legacy-shaped diagnostics container. V3-lite has no telemetry message and
// runtime link methods always return no value.
struct ControlTelemetry
{
  double yaw_position_error_rad = 0.0;
  double pitch_down_position_error_rad = 0.0;
  double yaw_rate_reference_rad_s = 0.0;
  double pitch_down_rate_reference_rad_s = 0.0;
  double yaw_rate_error_rad_s = 0.0;
  double pitch_down_rate_error_rad_s = 0.0;
  double yaw_output_fraction = 0.0;
  double pitch_down_output_fraction = 0.0;
  std::uint16_t yaw_encoder = 0;
  double pitch_motor_rad = 0.0;
  std::uint16_t control_loop_dt_us = 0;
  std::uint16_t control_loop_dt_max_us = 0;
  std::uint16_t rx_crc_error_count = 0;
  std::uint16_t rx_drop_count = 0;
  std::uint16_t yaw_saturation_count = 0;
  std::uint16_t pitch_saturation_count = 0;
};

}  // namespace sf2::protocol

#endif
