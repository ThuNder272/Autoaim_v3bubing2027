#include "protocol/gimbal_v3.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

#include "gimbal_v3_wire.h"

namespace sf2
{
namespace protocol
{
namespace
{

constexpr double kMicroradiansPerRadian = 1000000.0;
constexpr double kMillimetersPerMeter = 1000.0;
constexpr double kMillidegreesPerRadian = 180000.0 / std::acos(-1.0);
constexpr double kQ14Scale = 16384.0;
constexpr double kQuaternionNormTolerance = 0.1;
constexpr double kPi = std::acos(-1.0);
constexpr double kTwoPi = 2.0 * kPi;

constexpr std::uint16_t kReferenceControlEnable = 1u << 0;
constexpr std::uint16_t kReferenceTargetValid = 1u << 1;
constexpr std::uint16_t kReferenceFireRequest = 1u << 2;
constexpr std::uint16_t kReferenceVelocityValid = 1u << 3;
constexpr std::uint16_t kReferenceAccelerationValid = 1u << 4;
constexpr std::uint16_t kReferenceTimeSyncValid = 1u << 5;
constexpr std::uint16_t kStateAttitudeValid = 1u << 1;

bool rad_to_urad(double radians, std::int32_t & out)
{
  if (!std::isfinite(radians)) {
    return false;
  }
  const double scaled = radians * kMicroradiansPerRadian;
  if (!std::isfinite(scaled)
      || scaled < static_cast<double>(std::numeric_limits<std::int32_t>::min()) - 0.5
      || scaled > static_cast<double>(std::numeric_limits<std::int32_t>::max()) + 0.5) {
    return false;
  }
  const auto rounded = std::llround(scaled);
  if (rounded < std::numeric_limits<std::int32_t>::min()
      || rounded > std::numeric_limits<std::int32_t>::max()) {
    return false;
  }
  out = static_cast<std::int32_t>(rounded);
  return true;
}

bool double_to_q14(double value, std::int16_t & out)
{
  if (!std::isfinite(value)) {
    return false;
  }
  const double scaled = value * kQ14Scale;
  if (!std::isfinite(scaled)
      || scaled < static_cast<double>(std::numeric_limits<std::int16_t>::min()) - 0.5
      || scaled > static_cast<double>(std::numeric_limits<std::int16_t>::max()) + 0.5) {
    return false;
  }
  const auto rounded = std::llround(scaled);
  if (rounded < std::numeric_limits<std::int16_t>::min()
      || rounded > std::numeric_limits<std::int16_t>::max()) {
    return false;
  }
  out = static_cast<std::int16_t>(rounded);
  return true;
}

bool radians_to_millidegrees(double radians, std::int16_t & out)
{
  if (!std::isfinite(radians)) {
    return false;
  }
  const double scaled = radians * kMillidegreesPerRadian;
  if (!std::isfinite(scaled)
      || scaled < static_cast<double>(std::numeric_limits<std::int16_t>::min()) - 0.5
      || scaled > static_cast<double>(std::numeric_limits<std::int16_t>::max()) + 0.5) {
    return false;
  }
  const auto rounded = std::llround(scaled);
  if (rounded < std::numeric_limits<std::int16_t>::min()
      || rounded > std::numeric_limits<std::int16_t>::max()) {
    return false;
  }
  out = static_cast<std::int16_t>(rounded);
  return true;
}

bool fraction_to_permille(double fraction, std::int16_t & out)
{
  if (!std::isfinite(fraction)) {
    return false;
  }
  const double scaled = fraction * 1000.0;
  if (scaled < -1000.5 || scaled > 1000.5) {
    return false;
  }
  out = static_cast<std::int16_t>(std::llround(scaled));
  return out >= -1000 && out <= 1000;
}

double normalize_yaw(double yaw_rad)
{
  double normalized = std::remainder(yaw_rad, kTwoPi);
  if (normalized <= -kPi) {
    normalized += kTwoPi;
  }
  return normalized;
}

std::vector<std::uint8_t> make_frame(std::size_t size)
{
  return std::vector<std::uint8_t>(size);
}

template<typename WireValue, typename Encoder>
std::vector<std::uint8_t> encode_frame(
  std::size_t frame_size, Encoder encoder, std::uint16_t sequence, std::uint32_t sender_time_us,
  const WireValue & value)
{
  auto bytes = make_frame(frame_size);
  const auto encoded_size = encoder(bytes.data(), bytes.size(), sequence, sender_time_us, &value);
  if (encoded_size != bytes.size()) {
    return {};
  }
  return bytes;
}

}  // namespace

std::vector<std::uint8_t> encode_reference(
  const GimbalReference & reference, std::uint16_t sequence, std::uint32_t sender_time_us)
{
  gimbal_v3_reference_t wire{};
  wire.pose_epoch = reference.pose_epoch;
  wire.flags = (reference.control_enable ? kReferenceControlEnable : 0u)
               | (reference.target_valid ? kReferenceTargetValid : 0u)
               | (reference.fire_request ? kReferenceFireRequest : 0u)
               | (reference.velocity_valid ? kReferenceVelocityValid : 0u)
               | (reference.acceleration_valid ? kReferenceAccelerationValid : 0u)
               | (reference.time_sync_valid ? kReferenceTimeSyncValid : 0u);
  wire.reference_time_ec_us = reference.reference_time_ec_us;
  if (!std::isfinite(reference.yaw_rad)
      || !rad_to_urad(normalize_yaw(reference.yaw_rad), wire.yaw_ref_urad)
      || !rad_to_urad(reference.pitch_down_rad, wire.pitch_ref_urad)
      || !rad_to_urad(reference.yaw_rate_rad_s, wire.yaw_vel_ref_urad_s)
      || !rad_to_urad(reference.pitch_down_rate_rad_s, wire.pitch_vel_ref_urad_s)
      || !rad_to_urad(reference.yaw_acceleration_rad_s2, wire.yaw_acc_ref_urad_s2)
      || !rad_to_urad(reference.pitch_down_acceleration_rad_s2, wire.pitch_acc_ref_urad_s2)) {
    return {};
  }
  return encode_frame(
    GIMBAL_V3_REFERENCE_FRAME_SIZE, gimbal_v3_encode_reference, sequence, sender_time_us, wire);
}

std::optional<GimbalReference> decode_reference(std::span<const std::uint8_t> bytes)
{
  gimbal_v3_reference_t wire{};
  if (!gimbal_v3_decode_reference(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  GimbalReference reference;
  reference.pose_epoch = wire.pose_epoch;
  reference.control_enable = (wire.flags & kReferenceControlEnable) != 0;
  reference.target_valid = (wire.flags & kReferenceTargetValid) != 0;
  reference.fire_request = (wire.flags & kReferenceFireRequest) != 0;
  reference.velocity_valid = (wire.flags & kReferenceVelocityValid) != 0;
  reference.acceleration_valid = (wire.flags & kReferenceAccelerationValid) != 0;
  reference.time_sync_valid = (wire.flags & kReferenceTimeSyncValid) != 0;
  reference.reference_time_ec_us = wire.reference_time_ec_us;
  reference.yaw_rad = static_cast<double>(wire.yaw_ref_urad) / kMicroradiansPerRadian;
  reference.pitch_down_rad = static_cast<double>(wire.pitch_ref_urad) / kMicroradiansPerRadian;
  reference.yaw_rate_rad_s = static_cast<double>(wire.yaw_vel_ref_urad_s) / kMicroradiansPerRadian;
  reference.pitch_down_rate_rad_s = static_cast<double>(wire.pitch_vel_ref_urad_s) / kMicroradiansPerRadian;
  reference.yaw_acceleration_rad_s2 =
    static_cast<double>(wire.yaw_acc_ref_urad_s2) / kMicroradiansPerRadian;
  reference.pitch_down_acceleration_rad_s2 =
    static_cast<double>(wire.pitch_acc_ref_urad_s2) / kMicroradiansPerRadian;
  return reference;
}

std::vector<std::uint8_t> encode_state(
  const GimbalState & state, std::uint16_t sequence, std::uint32_t sender_time_us)
{
  gimbal_v3_state_t wire{};
  wire.pose_epoch = state.pose_epoch;
  wire.control_mode = state.control_mode;
  wire.status_flags = state.status_flags;
  if (state.attitude_valid) {
    wire.status_flags |= kStateAttitudeValid;
  } else {
    wire.status_flags &= static_cast<std::uint16_t>(~kStateAttitudeValid);
  }
  wire.last_command_sequence = state.last_command_sequence;
  wire.command_age_ms = state.command_age_ms;
  wire.echo_reference_time_ec_us = state.echo_reference_time_ec_us;
  if (!double_to_q14(state.attitude.w(), wire.qw_q14)
      || !double_to_q14(state.attitude.x(), wire.qx_q14)
      || !double_to_q14(state.attitude.y(), wire.qy_q14)
      || !double_to_q14(state.attitude.z(), wire.qz_q14)
      || !rad_to_urad(state.yaw_rad, wire.yaw_actual_urad)
      || !rad_to_urad(state.pitch_down_rad, wire.pitch_actual_urad)
      || !rad_to_urad(state.yaw_rate_rad_s, wire.yaw_rate_actual_urad_s)
      || !rad_to_urad(state.pitch_down_rate_rad_s, wire.pitch_rate_actual_urad_s)
      || !std::isfinite(state.bullet_speed_m_s) || state.bullet_speed_m_s < 0.0
      || state.bullet_speed_m_s > static_cast<double>(std::numeric_limits<std::uint16_t>::max())
                                     / kMillimetersPerMeter) {
    return {};
  }
  wire.bullet_speed_mm_s = static_cast<std::uint16_t>(std::llround(
    state.bullet_speed_m_s * kMillimetersPerMeter));
  wire.bullet_count = state.bullet_count;
  return encode_frame(GIMBAL_V3_STATE_FRAME_SIZE, gimbal_v3_encode_state, sequence, sender_time_us, wire);
}

std::optional<GimbalState> decode_state(std::span<const std::uint8_t> bytes)
{
  gimbal_v3_state_t wire{};
  if (!gimbal_v3_decode_state(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  GimbalState state;
  state.pose_epoch = wire.pose_epoch;
  state.control_mode = wire.control_mode;
  state.status_flags = wire.status_flags;
  state.attitude_valid = (wire.status_flags & kStateAttitudeValid) != 0;
  if (!state.attitude_valid) {
    return std::nullopt;
  }
  state.attitude = Eigen::Quaterniond(
    static_cast<double>(wire.qw_q14) / kQ14Scale, static_cast<double>(wire.qx_q14) / kQ14Scale,
    static_cast<double>(wire.qy_q14) / kQ14Scale, static_cast<double>(wire.qz_q14) / kQ14Scale);
  state.raw_attitude_norm = state.attitude.norm();
  if (!std::isfinite(state.attitude.w()) || !std::isfinite(state.attitude.x())
      || !std::isfinite(state.attitude.y()) || !std::isfinite(state.attitude.z())
      || std::abs(state.raw_attitude_norm - 1.0) > kQuaternionNormTolerance) {
    return std::nullopt;
  }
  state.attitude.normalize();
  state.last_command_sequence = wire.last_command_sequence;
  state.command_age_ms = wire.command_age_ms;
  state.echo_reference_time_ec_us = wire.echo_reference_time_ec_us;
  state.yaw_rad = static_cast<double>(wire.yaw_actual_urad) / kMicroradiansPerRadian;
  state.pitch_down_rad = static_cast<double>(wire.pitch_actual_urad) / kMicroradiansPerRadian;
  state.yaw_rate_rad_s = static_cast<double>(wire.yaw_rate_actual_urad_s) / kMicroradiansPerRadian;
  state.pitch_down_rate_rad_s = static_cast<double>(wire.pitch_rate_actual_urad_s) / kMicroradiansPerRadian;
  state.bullet_speed_m_s = static_cast<double>(wire.bullet_speed_mm_s) / kMillimetersPerMeter;
  state.bullet_count = wire.bullet_count;
  return state;
}

std::vector<std::uint8_t> encode_control_telemetry(
  const ControlTelemetry & telemetry, std::uint16_t sequence, std::uint32_t sender_time_us)
{
  gimbal_v3_telemetry_t wire{};
  if (!rad_to_urad(telemetry.yaw_position_error_rad, wire.yaw_position_error_urad)
      || !rad_to_urad(telemetry.pitch_down_position_error_rad, wire.pitch_position_error_urad)
      || !rad_to_urad(telemetry.yaw_rate_reference_rad_s, wire.yaw_rate_reference_urad_s)
      || !rad_to_urad(telemetry.pitch_down_rate_reference_rad_s, wire.pitch_rate_reference_urad_s)
      || !rad_to_urad(telemetry.yaw_rate_error_rad_s, wire.yaw_rate_error_urad_s)
      || !rad_to_urad(telemetry.pitch_down_rate_error_rad_s, wire.pitch_rate_error_urad_s)
      || !fraction_to_permille(telemetry.yaw_output_fraction, wire.yaw_output_permille)
      || !fraction_to_permille(telemetry.pitch_down_output_fraction, wire.pitch_output_permille)
      || !radians_to_millidegrees(telemetry.pitch_motor_rad, wire.pitch_motor_mdeg)) {
    return {};
  }
  wire.yaw_encoder = telemetry.yaw_encoder;
  wire.control_loop_dt_us = telemetry.control_loop_dt_us;
  wire.control_loop_dt_max_us = telemetry.control_loop_dt_max_us;
  wire.rx_crc_error_count = telemetry.rx_crc_error_count;
  wire.rx_drop_count = telemetry.rx_drop_count;
  wire.yaw_saturation_count = telemetry.yaw_saturation_count;
  wire.pitch_saturation_count = telemetry.pitch_saturation_count;
  return encode_frame(
    GIMBAL_V3_TELEMETRY_FRAME_SIZE, gimbal_v3_encode_telemetry, sequence, sender_time_us, wire);
}

std::optional<ControlTelemetry> decode_control_telemetry(std::span<const std::uint8_t> bytes)
{
  gimbal_v3_telemetry_t wire{};
  if (!gimbal_v3_decode_telemetry(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  ControlTelemetry telemetry;
  telemetry.yaw_position_error_rad = static_cast<double>(wire.yaw_position_error_urad) / kMicroradiansPerRadian;
  telemetry.pitch_down_position_error_rad = static_cast<double>(wire.pitch_position_error_urad) / kMicroradiansPerRadian;
  telemetry.yaw_rate_reference_rad_s = static_cast<double>(wire.yaw_rate_reference_urad_s) / kMicroradiansPerRadian;
  telemetry.pitch_down_rate_reference_rad_s = static_cast<double>(wire.pitch_rate_reference_urad_s) / kMicroradiansPerRadian;
  telemetry.yaw_rate_error_rad_s = static_cast<double>(wire.yaw_rate_error_urad_s) / kMicroradiansPerRadian;
  telemetry.pitch_down_rate_error_rad_s = static_cast<double>(wire.pitch_rate_error_urad_s) / kMicroradiansPerRadian;
  telemetry.yaw_output_fraction = static_cast<double>(wire.yaw_output_permille) / 1000.0;
  telemetry.pitch_down_output_fraction = static_cast<double>(wire.pitch_output_permille) / 1000.0;
  telemetry.yaw_encoder = wire.yaw_encoder;
  telemetry.pitch_motor_rad = static_cast<double>(wire.pitch_motor_mdeg) / kMillidegreesPerRadian;
  telemetry.control_loop_dt_us = wire.control_loop_dt_us;
  telemetry.control_loop_dt_max_us = wire.control_loop_dt_max_us;
  telemetry.rx_crc_error_count = wire.rx_crc_error_count;
  telemetry.rx_drop_count = wire.rx_drop_count;
  telemetry.yaw_saturation_count = wire.yaw_saturation_count;
  telemetry.pitch_saturation_count = wire.pitch_saturation_count;
  return telemetry;
}

std::vector<std::uint8_t> encode_sync_request(
  const SyncRequest & request, std::uint16_t sequence, std::uint32_t sender_time_us)
{
  const gimbal_v3_sync_request_t wire{request.sync_id, request.t1_vision_us};
  return encode_frame(
    GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE, gimbal_v3_encode_sync_request, sequence, sender_time_us, wire);
}

std::optional<SyncRequest> decode_sync_request(std::span<const std::uint8_t> bytes)
{
  gimbal_v3_sync_request_t wire{};
  if (!gimbal_v3_decode_sync_request(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  return SyncRequest{wire.sync_id, wire.t1_vision_us};
}

std::vector<std::uint8_t> encode_sync_response(
  const SyncResponse & response, std::uint16_t sequence, std::uint32_t sender_time_us)
{
  const gimbal_v3_sync_response_t wire{
    response.sync_id, response.t1_vision_us, response.t2_ec_receive_us, response.t3_ec_send_us};
  return encode_frame(
    GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE, gimbal_v3_encode_sync_response, sequence, sender_time_us,
    wire);
}

std::optional<SyncResponse> decode_sync_response(std::span<const std::uint8_t> bytes)
{
  gimbal_v3_sync_response_t wire{};
  if (!gimbal_v3_decode_sync_response(bytes.data(), bytes.size(), &wire)) {
    return std::nullopt;
  }
  return SyncResponse{wire.sync_id, wire.t1_vision_us, wire.t2_ec_receive_us, wire.t3_ec_send_us};
}

}  // namespace protocol
}  // namespace sf2
