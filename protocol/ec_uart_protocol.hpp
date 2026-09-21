#ifndef SF2_CPP__PROTOCOL__EC_UART_PROTOCOL_HPP
#define SF2_CPP__PROTOCOL__EC_UART_PROTOCOL_HPP

#include <cstdint>
#include <optional>
#include <span>

#include <Eigen/Geometry>

namespace sf2
{
namespace protocol
{

struct LegacyFeedbackPacket
{
  std::uint8_t mode = 0;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  std::uint8_t shoot = 0;
  std::uint16_t yaw_raw = 0;
  std::uint16_t pitch_raw = 0;
};

struct LatencyEchoPacket
{
  std::uint32_t echoed_timestamp_ms = 0;
  bool quaternion_valid = false;
  std::int16_t qx_raw = 0;
  std::int16_t qy_raw = 0;
  std::int16_t qz_raw = 0;
  std::int16_t qw_raw = 0;
  std::uint8_t flags = 0;
};

struct DebugTelemetryPacket
{
  std::uint8_t version = 0;
  std::uint8_t length = 0;
  std::uint8_t flags = 0;
  std::uint16_t telemetry_sequence = 0;
  std::uint32_t board_tick_ms = 0;
  std::uint16_t aim_age_ms = 0;
  std::int16_t yaw_speed_set_rpm = 0;
  std::int16_t yaw_speed_feedback_rpm = 0;
  std::int16_t yaw_current_command = 0;
  std::int16_t yaw_current_feedback = 0;
  std::uint16_t yaw_encoder = 0;
  std::int16_t pitch_position_set_centideg = 0;
  std::int16_t pitch_position_feedback_centideg = 0;
  std::uint16_t yaw_setpoint_ecd = 0xFFFF;
};

std::uint8_t crc8_sae_j1850(std::span<const std::uint8_t> bytes);

std::optional<LegacyFeedbackPacket> parse_legacy_feedback_packet(std::span<const std::uint8_t> bytes);

std::optional<LatencyEchoPacket> parse_latency_echo_packet(std::span<const std::uint8_t> bytes);

std::optional<DebugTelemetryPacket> parse_debug_telemetry_packet(std::span<const std::uint8_t> bytes);

bool debug_telemetry_has_yaw_setpoint(const DebugTelemetryPacket & packet);

std::optional<Eigen::Quaterniond> valid_optional_quaternion(const LatencyEchoPacket & packet);

}  // namespace protocol
}  // namespace sf2

#endif  // SF2_CPP__PROTOCOL__EC_UART_PROTOCOL_HPP
