#ifndef SF2_CPP__PROTOCOL__GIMBAL_V3_HPP
#define SF2_CPP__PROTOCOL__GIMBAL_V3_HPP

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <Eigen/Geometry>

namespace sf2
{
namespace protocol
{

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

struct GimbalState
{
  std::uint16_t pose_epoch = 0;
  std::uint8_t control_mode = 0;
  std::uint16_t status_flags = 0;
  bool attitude_valid = false;
  std::uint16_t last_command_sequence = 0;
  std::uint16_t command_age_ms = 0;
  std::uint32_t echo_reference_time_ec_us = 0;
  Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
  double raw_attitude_norm = 1.0;
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double pitch_down_rate_rad_s = 0.0;
  double bullet_speed_m_s = 0.0;
  std::uint16_t bullet_count = 0;
};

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

struct SyncRequest
{
  std::uint16_t sync_id = 0;
  std::uint32_t t1_vision_us = 0;

  bool operator==(const SyncRequest &) const = default;
};

struct SyncResponse
{
  std::uint16_t sync_id = 0;
  std::uint32_t t1_vision_us = 0;
  std::uint32_t t2_ec_receive_us = 0;
  std::uint32_t t3_ec_send_us = 0;

  bool operator==(const SyncResponse &) const = default;
};

std::vector<std::uint8_t> encode_reference(
  const GimbalReference & reference, std::uint16_t sequence, std::uint32_t sender_time_us);
std::optional<GimbalReference> decode_reference(std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_state(
  const GimbalState & state, std::uint16_t sequence, std::uint32_t sender_time_us);
std::optional<GimbalState> decode_state(std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_control_telemetry(
  const ControlTelemetry & telemetry, std::uint16_t sequence, std::uint32_t sender_time_us);
std::optional<ControlTelemetry> decode_control_telemetry(std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_sync_request(
  const SyncRequest & request, std::uint16_t sequence, std::uint32_t sender_time_us);
std::optional<SyncRequest> decode_sync_request(std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_sync_response(
  const SyncResponse & response, std::uint16_t sequence, std::uint32_t sender_time_us);
std::optional<SyncResponse> decode_sync_response(std::span<const std::uint8_t> bytes);

}  // namespace protocol
}  // namespace sf2

#endif  // SF2_CPP__PROTOCOL__GIMBAL_V3_HPP
