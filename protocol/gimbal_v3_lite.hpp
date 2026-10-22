#ifndef SF2_CPP__PROTOCOL__GIMBAL_V3_LITE_HPP
#define SF2_CPP__PROTOCOL__GIMBAL_V3_LITE_HPP

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <Eigen/Geometry>

#include "gimbal_v3_lite_wire.h"

namespace sf2::protocol
{

struct AbsoluteAimCommand
{
  bool control_enable = false;
  bool target_valid = false;
  bool fire_request = false;
  bool reference_time_valid = false;
  std::uint16_t sequence = 0;
  std::uint8_t pose_epoch = 0;
  std::uint32_t reference_time_ec_us = 0;
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
};

struct GimbalPoseState
{
  std::uint8_t control_mode = GIMBAL_V3_LITE_MODE_MANUAL_IDLE;
  std::uint8_t status_flags = 0;
  std::uint8_t pose_epoch = 0;
  std::uint16_t ack_command_sequence = 0;
  std::uint32_t sample_time_ec_us = 0;
  std::uint16_t command_age_ms = 0xFFFFu;
  Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();
  double raw_attitude_norm = 1.0;
  bool attitude_valid = false;
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double pitch_down_rate_rad_s = 0.0;
};

struct LiteSyncRequest
{
  std::uint8_t sync_id = 0;
  std::uint32_t t1_vision_us = 0;
  bool operator==(const LiteSyncRequest &) const = default;
};

struct LiteSyncResponse
{
  std::uint8_t sync_id = 0;
  std::uint32_t t1_vision_us = 0;
  std::uint32_t t2_ec_receive_us = 0;
  std::uint32_t t3_ec_send_us = 0;
  bool operator==(const LiteSyncResponse &) const = default;
};

std::vector<std::uint8_t> encode_command(const AbsoluteAimCommand & command);
std::optional<AbsoluteAimCommand> decode_command(std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_pose(const GimbalPoseState & pose);
std::optional<GimbalPoseState> decode_pose(std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_lite_sync_request(const LiteSyncRequest & request);
std::optional<LiteSyncRequest> decode_lite_sync_request(
  std::span<const std::uint8_t> bytes);

std::vector<std::uint8_t> encode_lite_sync_response(const LiteSyncResponse & response);
std::optional<LiteSyncResponse> decode_lite_sync_response(
  std::span<const std::uint8_t> bytes);

}  // namespace sf2::protocol

#endif
