#ifndef SF2_CPP__PROTOCOL__ARMOR_PACKET_HPP
#define SF2_CPP__PROTOCOL__ARMOR_PACKET_HPP

#include <array>
#include <cstdint>

namespace sf2
{
namespace protocol
{

struct AimPacketCommand
{
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  int armor_x = 0;
  int armor_y = 0;
  bool has_target = false;
  bool fire = false;
  // Filled by UartLink just before send. The EC board echoes this value back
  // in the IMU feedback packet so vision can compute one-way transport latency.
  std::uint32_t tx_timestamp_ms = 0;
};

std::array<uint8_t, 16> build_armor_packet(
  const AimPacketCommand & command, double angle_scale = 100.0);

}  // namespace protocol
}  // namespace sf2

#endif  // SF2_CPP__PROTOCOL__ARMOR_PACKET_HPP
