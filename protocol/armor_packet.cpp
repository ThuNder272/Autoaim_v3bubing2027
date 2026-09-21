#include "protocol/armor_packet.hpp"

#include <algorithm>
#include <cmath>

namespace sf2
{
namespace protocol
{
namespace
{
uint16_t clamp_u16(long value)
{
  return static_cast<uint16_t>(std::clamp(value, 0L, 65535L));
}

int16_t clamp_i16(long value)
{
  return static_cast<int16_t>(std::clamp(value, -32768L, 32767L));
}
}  // namespace

std::array<uint8_t, 16> build_armor_packet(const AimPacketCommand & command, double angle_scale)
{
  const auto yaw_scaled = clamp_i16(std::lround(command.yaw_deg * angle_scale));
  const auto pitch_scaled = clamp_i16(std::lround(command.pitch_deg * angle_scale));
  const auto x = clamp_u16(command.armor_x);
  const auto y = clamp_u16(command.armor_y);
  const auto ts = command.tx_timestamp_ms;

  return {
    0x43,
    static_cast<uint8_t>(command.has_target ? 0x01 : 0x00),
    static_cast<uint8_t>(command.fire ? 0x01 : 0x00),
    static_cast<uint8_t>(yaw_scaled & 0xFF),
    static_cast<uint8_t>((yaw_scaled >> 8) & 0xFF),
    static_cast<uint8_t>(pitch_scaled & 0xFF),
    static_cast<uint8_t>((pitch_scaled >> 8) & 0xFF),
    static_cast<uint8_t>(x & 0xFF),
    static_cast<uint8_t>((x >> 8) & 0xFF),
    static_cast<uint8_t>(y & 0xFF),
    static_cast<uint8_t>((y >> 8) & 0xFF),
    static_cast<uint8_t>(ts & 0xFF),
    static_cast<uint8_t>((ts >> 8) & 0xFF),
    static_cast<uint8_t>((ts >> 16) & 0xFF),
    static_cast<uint8_t>((ts >> 24) & 0xFF),
    0xFF};
}

}  // namespace protocol
}  // namespace sf2
