#include "protocol/gimbal_v3_lite.hpp"

#include <cmath>
#include <limits>
#include <numbers>

namespace sf2::protocol
{
namespace
{
constexpr double kQ14Scale = 16384.0;
constexpr double kCentidegreesPerRadian = 18000.0 / std::numbers::pi;
constexpr double kRadiansPerCentidegree = std::numbers::pi / 18000.0;
constexpr double kQuaternionNormMinimum = 0.98;
constexpr double kQuaternionNormMaximum = 1.02;

double normalize_yaw(double value)
{
  value = std::fmod(value + std::numbers::pi, 2.0 * std::numbers::pi);
  if (value < 0.0) {
    value += 2.0 * std::numbers::pi;
  }
  return value - std::numbers::pi;
}

bool angle_to_centidegrees(double radians, bool yaw, std::int16_t & output)
{
  if (!std::isfinite(radians)) {
    return false;
  }
  if (yaw) {
    radians = normalize_yaw(radians);
  } else if (radians < -std::numbers::pi || radians > std::numbers::pi) {
    return false;
  }
  auto scaled = std::llround(radians * kCentidegreesPerRadian);
  if (yaw && scaled == 18000) {
    scaled = -18000;
  }
  if (scaled < std::numeric_limits<std::int16_t>::min() ||
      scaled > std::numeric_limits<std::int16_t>::max())
  {
    return false;
  }
  output = static_cast<std::int16_t>(scaled);
  return true;
}

bool quaternion_to_q14(double value, std::int16_t & output)
{
  if (!std::isfinite(value) || value < -1.0 || value > 1.0) {
    return false;
  }
  output = static_cast<std::int16_t>(std::llround(value * kQ14Scale));
  return true;
}
}  // namespace

std::vector<std::uint8_t> encode_command(const AbsoluteAimCommand & command)
{
  gimbal_v3_lite_command_t wire{};
  if (!angle_to_centidegrees(command.yaw_rad, true, wire.aim_yaw_cdeg) ||
      !angle_to_centidegrees(
        -command.pitch_down_rad, false, wire.aim_pitch_cdeg))
  {
    return {};
  }
  wire.flags =
    (command.control_enable ? GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE : 0u) |
    (command.target_valid ? GIMBAL_V3_LITE_FLAG_TARGET_VALID : 0u) |
    (command.fire_request ? GIMBAL_V3_LITE_FLAG_FIRE_REQUEST : 0u) |
    (command.reference_time_valid ?
      GIMBAL_V3_LITE_FLAG_REFERENCE_TIME_VALID : 0u);
  wire.command_sequence = command.sequence;
  wire.pose_epoch = command.pose_epoch;
  wire.reference_time_ec_us = command.reference_time_ec_us;
  std::vector<std::uint8_t> bytes(GIMBAL_V3_LITE_COMMAND_FRAME_SIZE);
  const auto size =
    gimbal_v3_lite_encode_command(bytes.data(), bytes.size(), &wire);
  if (size == 0u) {
    return {};
  }
  return bytes;
}

std::optional<AbsoluteAimCommand> decode_command(
  std::span<const std::uint8_t> bytes)
{
  gimbal_v3_lite_command_t wire{};
  if (!gimbal_v3_lite_decode_command(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  AbsoluteAimCommand command;
  command.control_enable =
    (wire.flags & GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE) != 0u;
  command.target_valid =
    (wire.flags & GIMBAL_V3_LITE_FLAG_TARGET_VALID) != 0u;
  command.fire_request =
    (wire.flags & GIMBAL_V3_LITE_FLAG_FIRE_REQUEST) != 0u;
  command.reference_time_valid =
    (wire.flags & GIMBAL_V3_LITE_FLAG_REFERENCE_TIME_VALID) != 0u;
  command.sequence = wire.command_sequence;
  command.pose_epoch = wire.pose_epoch;
  command.reference_time_ec_us = wire.reference_time_ec_us;
  command.yaw_rad = wire.aim_yaw_cdeg * kRadiansPerCentidegree;
  command.pitch_down_rad =
    -wire.aim_pitch_cdeg * kRadiansPerCentidegree;
  return command;
}

std::vector<std::uint8_t> encode_pose(const GimbalPoseState & pose)
{
  gimbal_v3_lite_pose_t wire{};
  wire.control_mode = pose.control_mode;
  wire.status_flags = pose.status_flags;
  wire.pose_epoch = pose.pose_epoch;
  wire.ack_command_sequence = pose.ack_command_sequence;
  wire.sample_time_ec_us = pose.sample_time_ec_us;
  wire.command_age_ms = pose.command_age_ms;
  Eigen::Quaterniond attitude = pose.attitude;
  if (!std::isfinite(attitude.norm()) || attitude.norm() == 0.0) {
    return {};
  }
  attitude.normalize();
  if (!quaternion_to_q14(attitude.w(), wire.qw_q14) ||
      !quaternion_to_q14(attitude.x(), wire.qx_q14) ||
      !quaternion_to_q14(attitude.y(), wire.qy_q14) ||
      !quaternion_to_q14(attitude.z(), wire.qz_q14))
  {
    return {};
  }
  std::vector<std::uint8_t> bytes(GIMBAL_V3_LITE_POSE_FRAME_SIZE);
  if (gimbal_v3_lite_encode_pose(bytes.data(), bytes.size(), &wire) == 0u) {
    return {};
  }
  return bytes;
}

std::optional<GimbalPoseState> decode_pose(
  std::span<const std::uint8_t> bytes)
{
  gimbal_v3_lite_pose_t wire{};
  if (!gimbal_v3_lite_decode_pose(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  GimbalPoseState pose;
  pose.control_mode = wire.control_mode;
  pose.status_flags = wire.status_flags;
  pose.pose_epoch = wire.pose_epoch;
  pose.ack_command_sequence = wire.ack_command_sequence;
  pose.sample_time_ec_us = wire.sample_time_ec_us;
  pose.command_age_ms = wire.command_age_ms;
  pose.attitude_valid =
    (wire.status_flags & GIMBAL_V3_LITE_STATUS_IMU_VALID) != 0u &&
    (wire.status_flags & GIMBAL_V3_LITE_STATUS_ZERO_READY) != 0u &&
    wire.pose_epoch != 0u;
  pose.attitude = Eigen::Quaterniond(
    wire.qw_q14 / kQ14Scale, wire.qx_q14 / kQ14Scale,
    wire.qy_q14 / kQ14Scale, wire.qz_q14 / kQ14Scale);
  pose.raw_attitude_norm = pose.attitude.norm();
  if (!std::isfinite(pose.raw_attitude_norm) ||
      pose.raw_attitude_norm < kQuaternionNormMinimum ||
      pose.raw_attitude_norm > kQuaternionNormMaximum)
  {
    return std::nullopt;
  }
  pose.attitude.normalize();
  return pose;
}

std::vector<std::uint8_t> encode_lite_sync_request(
  const LiteSyncRequest & request)
{
  const gimbal_v3_lite_sync_request_t wire{
    request.sync_id, request.t1_vision_us};
  std::vector<std::uint8_t> bytes(GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE);
  if (gimbal_v3_lite_encode_sync_request(
      bytes.data(), bytes.size(), &wire) == 0u)
  {
    return {};
  }
  return bytes;
}

std::optional<LiteSyncRequest> decode_lite_sync_request(
  std::span<const std::uint8_t> bytes)
{
  gimbal_v3_lite_sync_request_t wire{};
  if (!gimbal_v3_lite_decode_sync_request(
      bytes.data(), bytes.size(), &wire))
  {
    return std::nullopt;
  }
  return LiteSyncRequest{wire.sync_id, wire.t1_vision_us};
}

std::vector<std::uint8_t> encode_lite_sync_response(
  const LiteSyncResponse & response)
{
  const gimbal_v3_lite_sync_response_t wire{
    response.sync_id, response.t1_vision_us,
    response.t2_ec_receive_us, response.t3_ec_send_us};
  std::vector<std::uint8_t> bytes(GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE);
  if (gimbal_v3_lite_encode_sync_response(
      bytes.data(), bytes.size(), &wire) == 0u)
  {
    return {};
  }
  return bytes;
}

std::optional<LiteSyncResponse> decode_lite_sync_response(
  std::span<const std::uint8_t> bytes)
{
  gimbal_v3_lite_sync_response_t wire{};
  if (!gimbal_v3_lite_decode_sync_response(
      bytes.data(), bytes.size(), &wire))
  {
    return std::nullopt;
  }
  return LiteSyncResponse{
    wire.sync_id, wire.t1_vision_us,
    wire.t2_ec_receive_us, wire.t3_ec_send_us};
}

}  // namespace sf2::protocol
