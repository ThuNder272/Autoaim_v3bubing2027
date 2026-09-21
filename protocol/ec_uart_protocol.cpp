#include "protocol/ec_uart_protocol.hpp"

#include <cmath>
#include <limits>

namespace sf2
{
namespace protocol
{
namespace
{

constexpr std::size_t kLegacyFeedbackPacketSize = 8;
constexpr std::size_t kLatencyEchoPacketSize = 16;
constexpr std::uint8_t kLegacyFeedbackSof = 0xAA;
constexpr std::uint8_t kLegacyFeedbackEof = 0xBB;
constexpr std::uint8_t kLatencyEchoSof = 0xAC;
constexpr std::uint8_t kLatencyEchoVersion = 0x01;
constexpr std::uint8_t kLatencyEchoEof = 0xCA;
constexpr std::uint8_t kDebugTelemetrySof = 0xAD;
constexpr std::uint8_t kDebugTelemetryVersion = 0x02;
constexpr std::uint8_t kDebugTelemetryEof = 0xDA;
constexpr std::size_t kDebugTelemetryMinLength = 58;
constexpr std::size_t kDebugTelemetryMaxLength = 128;
constexpr std::uint16_t kYawSetpointNone = 0xFFFF;
constexpr std::uint8_t kQuaternionValidFlag = 0x01;
constexpr double kQuaternionScale = 10000.0;
constexpr double kQuaternionNormTolerance = 0.1;
constexpr double kFeedbackAngleScale = 65535.0;
constexpr double kFeedbackAngleSpanDeg = 360.0;
constexpr double kFeedbackAngleOffsetDeg = 180.0;

std::uint16_t read_u16_le(std::span<const std::uint8_t> bytes, std::size_t offset)
{
  return static_cast<std::uint16_t>(bytes[offset] | (bytes[offset + 1] << 8));
}

std::uint32_t read_u32_le(std::span<const std::uint8_t> bytes, std::size_t offset)
{
  return static_cast<std::uint32_t>(
    bytes[offset]
    | (bytes[offset + 1] << 8)
    | (bytes[offset + 2] << 16)
    | (bytes[offset + 3] << 24));
}

std::int16_t read_i16_le(std::span<const std::uint8_t> bytes, std::size_t offset)
{
  return static_cast<std::int16_t>(read_u16_le(bytes, offset));
}

double decode_feedback_angle_deg(std::uint16_t raw)
{
  return static_cast<double>(raw) / kFeedbackAngleScale * kFeedbackAngleSpanDeg
         - kFeedbackAngleOffsetDeg;
}

}  // namespace

std::uint8_t crc8_sae_j1850(std::span<const std::uint8_t> bytes)
{
  std::uint8_t crc = 0xFF;
  for (const auto byte : bytes) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x80u) != 0) {
        crc = static_cast<std::uint8_t>((crc << 1) ^ 0x1D);
      } else {
        crc = static_cast<std::uint8_t>(crc << 1);
      }
    }
  }
  return static_cast<std::uint8_t>(crc ^ 0xFF);
}

std::optional<LegacyFeedbackPacket> parse_legacy_feedback_packet(std::span<const std::uint8_t> bytes)
{
  if (bytes.size() != kLegacyFeedbackPacketSize) {
    return std::nullopt;
  }
  if (bytes[0] != kLegacyFeedbackSof || bytes[7] != kLegacyFeedbackEof) {
    return std::nullopt;
  }

  LegacyFeedbackPacket packet;
  packet.mode = bytes[1];
  packet.yaw_raw = read_u16_le(bytes, 2);
  packet.pitch_raw = read_u16_le(bytes, 4);
  packet.shoot = bytes[6];
  packet.yaw_deg = decode_feedback_angle_deg(packet.yaw_raw);
  packet.pitch_deg = decode_feedback_angle_deg(packet.pitch_raw);
  return packet;
}

std::optional<LatencyEchoPacket> parse_latency_echo_packet(std::span<const std::uint8_t> bytes)
{
  if (bytes.size() != kLatencyEchoPacketSize) {
    return std::nullopt;
  }
  if (bytes[0] != kLatencyEchoSof || bytes[1] != kLatencyEchoVersion || bytes[15] != kLatencyEchoEof) {
    return std::nullopt;
  }

  LatencyEchoPacket packet;
  packet.echoed_timestamp_ms = read_u32_le(bytes, 2);
  packet.qx_raw = read_i16_le(bytes, 6);
  packet.qy_raw = read_i16_le(bytes, 8);
  packet.qz_raw = read_i16_le(bytes, 10);
  packet.qw_raw = read_i16_le(bytes, 12);
  packet.flags = bytes[14];
  packet.quaternion_valid = (packet.flags & kQuaternionValidFlag) != 0;
  return packet;
}

std::optional<DebugTelemetryPacket> parse_debug_telemetry_packet(std::span<const std::uint8_t> bytes)
{
  if (bytes.size() < 3) {
    return std::nullopt;
  }
  if (bytes[0] != kDebugTelemetrySof) {
    return std::nullopt;
  }
  const auto version = bytes[1];
  const auto length = static_cast<std::size_t>(bytes[2]);
  if (version != kDebugTelemetryVersion) {
    return std::nullopt;
  }
  if (length < kDebugTelemetryMinLength || length > kDebugTelemetryMaxLength || bytes.size() != length) {
    return std::nullopt;
  }
  const std::size_t crc_offset = length - 2;
  const std::size_t eof_offset = length - 1;
  if (bytes[eof_offset] != kDebugTelemetryEof) {
    return std::nullopt;
  }
  if (bytes[crc_offset] != crc8_sae_j1850(bytes.first(crc_offset))) {
    return std::nullopt;
  }

  DebugTelemetryPacket packet;
  packet.version = version;
  packet.length = static_cast<std::uint8_t>(length);
  packet.flags = bytes[3];
  packet.telemetry_sequence = read_u16_le(bytes, 4);
  packet.board_tick_ms = read_u32_le(bytes, 6);
  packet.aim_age_ms = read_u16_le(bytes, 20);
  packet.yaw_speed_set_rpm = read_i16_le(bytes, 32);
  packet.yaw_speed_feedback_rpm = read_i16_le(bytes, 34);
  packet.yaw_current_command = read_i16_le(bytes, 36);
  packet.yaw_current_feedback = read_i16_le(bytes, 38);
  packet.yaw_encoder = read_u16_le(bytes, 40);
  packet.pitch_position_set_centideg = read_i16_le(bytes, 42);
  packet.pitch_position_feedback_centideg = read_i16_le(bytes, 44);
  packet.yaw_setpoint_ecd = read_u16_le(bytes, 54);
  return packet;
}

bool debug_telemetry_has_yaw_setpoint(const DebugTelemetryPacket & packet)
{
  return packet.yaw_setpoint_ecd != kYawSetpointNone;
}

std::optional<Eigen::Quaterniond> valid_optional_quaternion(const LatencyEchoPacket & packet)
{
  if (!packet.quaternion_valid) {
    return std::nullopt;
  }

  const Eigen::Quaterniond quaternion(
    static_cast<double>(packet.qw_raw) / kQuaternionScale,
    static_cast<double>(packet.qx_raw) / kQuaternionScale,
    static_cast<double>(packet.qy_raw) / kQuaternionScale,
    static_cast<double>(packet.qz_raw) / kQuaternionScale);

  if (!std::isfinite(quaternion.w())
      || !std::isfinite(quaternion.x())
      || !std::isfinite(quaternion.y())
      || !std::isfinite(quaternion.z())) {
    return std::nullopt;
  }

  const double norm_error = std::abs(quaternion.norm() - 1.0);
  if (norm_error > kQuaternionNormTolerance) {
    return std::nullopt;
  }

  return quaternion;
}

}  // namespace protocol
}  // namespace sf2
