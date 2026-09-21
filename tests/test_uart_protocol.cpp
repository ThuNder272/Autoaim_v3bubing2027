#include <array>
#include <cstdint>
#include <span>
#include <vector>
#include <algorithm>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "protocol/armor_packet.hpp"
#include "protocol/ec_uart_protocol.hpp"

using sf2::protocol::AimPacketCommand;
using sf2::protocol::build_armor_packet;
using sf2::protocol::LegacyFeedbackPacket;
using sf2::protocol::LatencyEchoPacket;
using sf2::protocol::parse_latency_echo_packet;
using sf2::protocol::parse_legacy_feedback_packet;
using sf2::protocol::valid_optional_quaternion;

TEST(UartProtocol, BuildsStrictTimestamp16AimPacket)
{
  AimPacketCommand cmd;
  cmd.has_target = true;
  cmd.fire = true;
  cmd.yaw_deg = 10.0;
  cmd.pitch_deg = -5.0;
  cmd.armor_x = 320;
  cmd.armor_y = 240;
  cmd.tx_timestamp_ms = 0x01020304;
  EXPECT_EQ(
    build_armor_packet(cmd),
    (std::array<std::uint8_t, 16>{
      0x43, 0x01, 0x01, 0xE8, 0x03, 0x0C, 0xFE, 0x40,
      0x01, 0xF0, 0x00, 0x04, 0x03, 0x02, 0x01, 0xFF}));
}

TEST(UartProtocol, BuildsEmptyAimPacket)
{
  AimPacketCommand cmd;
  EXPECT_EQ(
    build_armor_packet(cmd),
    (std::array<std::uint8_t, 16>{
      0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF}));
}

TEST(UartProtocol, SaturatesAngleToInt16Range)
{
  AimPacketCommand cmd;
  cmd.has_target = true;
  cmd.yaw_deg = 400.0;
  cmd.pitch_deg = -400.0;
  const auto packet = build_armor_packet(cmd);
  EXPECT_EQ(packet[3], 0xFF);
  EXPECT_EQ(packet[4], 0x7F);  // 32767
  EXPECT_EQ(packet[5], 0x00);
  EXPECT_EQ(packet[6], 0x80);  // -32768
}

TEST(UartProtocol, SaturatesPixelsToUint16Range)
{
  AimPacketCommand cmd;
  cmd.has_target = true;
  cmd.armor_x = -1;
  cmd.armor_y = 70000;
  const auto packet = build_armor_packet(cmd);
  EXPECT_EQ(packet[7], 0x00);
  EXPECT_EQ(packet[8], 0x00);
  EXPECT_EQ(packet[9], 0xFF);
  EXPECT_EQ(packet[10], 0xFF);
}

TEST(UartProtocol, EncodesLittleEndianSignedAngles)
{
  AimPacketCommand cmd;
  cmd.has_target = true;
  cmd.yaw_deg = -1.23;
  cmd.pitch_deg = 2.47;
  const auto packet = build_armor_packet(cmd);
  const auto yaw_raw = static_cast<std::int16_t>(packet[3] | (packet[4] << 8));
  const auto pitch_raw = static_cast<std::int16_t>(packet[5] | (packet[6] << 8));
  EXPECT_EQ(yaw_raw, -123);
  EXPECT_EQ(pitch_raw, 247);
}

TEST(UartProtocol, ParsesLegacyFeedbackPacket)
{
  const auto result = parse_legacy_feedback_packet(
    std::array<std::uint8_t, 8>{0xAA, 2, 0x00, 0x80, 0x00, 0x80, 1, 0xBB});
  EXPECT_TRUE(result);
  EXPECT_EQ(result->mode, 2);
  EXPECT_EQ(result->shoot, 1);
  EXPECT_NEAR(result->yaw_deg, 0.0, 0.01);
  EXPECT_NEAR(result->pitch_deg, 0.0, 0.01);
}

TEST(UartProtocol, RejectsLegacyFeedbackWrongLength)
{
  EXPECT_FALSE(parse_legacy_feedback_packet(std::array<std::uint8_t, 7>{0xAA, 0, 0, 0, 0, 0, 0xBB}));
  EXPECT_FALSE(parse_legacy_feedback_packet(std::array<std::uint8_t, 9>{0xAA, 0, 0, 0, 0, 0, 0, 0, 0xBB}));
}

TEST(UartProtocol, RejectsLegacyFeedbackWrongSofOrEof)
{
  EXPECT_FALSE(parse_legacy_feedback_packet(
    std::array<std::uint8_t, 8>{0xAB, 0, 0, 0, 0, 0, 0, 0xBB}));
  EXPECT_FALSE(parse_legacy_feedback_packet(
    std::array<std::uint8_t, 8>{0xAA, 0, 0, 0, 0, 0, 0, 0xBC}));
}

TEST(UartProtocol, ParsesLatencyEchoWithZeroOptionalFields)
{
  const std::array<std::uint8_t, 16> zero_optional{
    0xAC, 0x01, 0x04, 0x03, 0x02, 0x01,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCA};
  const auto echo = parse_latency_echo_packet(zero_optional);
  ASSERT_TRUE(echo);
  EXPECT_EQ(echo->echoed_timestamp_ms, 0x01020304u);
  EXPECT_FALSE(echo->quaternion_valid);
}

TEST(UartProtocol, RejectsLatencyEchoWrongLength)
{
  EXPECT_FALSE(parse_latency_echo_packet(std::array<std::uint8_t, 15>{
    0xAC, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCA}));
}

TEST(UartProtocol, RejectsLatencyEchoWrongSofVersionOrEof)
{
  const std::array<std::uint8_t, 16> bad_sof{
    0xAD, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCA};
  const std::array<std::uint8_t, 16> bad_version{
    0xAC, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCA};
  const std::array<std::uint8_t, 16> bad_eof{
    0xAC, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCB};
  EXPECT_FALSE(parse_latency_echo_packet(bad_sof));
  EXPECT_FALSE(parse_latency_echo_packet(bad_version));
  EXPECT_FALSE(parse_latency_echo_packet(bad_eof));
}

TEST(UartProtocol, BadQuaternionDoesNotInvalidateEcho)
{
  const std::array<std::uint8_t, 16> bad_quat{
    0xAC, 0x01, 0x04, 0x03, 0x02, 0x01,
    0xFF, 0x7F, 0xFF, 0x7F, 0xFF, 0x7F, 0xFF, 0x7F, 0x01, 0xCA};
  const auto echo = parse_latency_echo_packet(bad_quat);
  ASSERT_TRUE(echo);
  EXPECT_EQ(echo->echoed_timestamp_ms, 0x01020304u);
  EXPECT_TRUE(echo->quaternion_valid);
  EXPECT_FALSE(valid_optional_quaternion(*echo).has_value());
}

TEST(UartProtocol, ValidOptionalQuaternionWhenFlagsAndNormOk)
{
  LatencyEchoPacket packet;
  packet.echoed_timestamp_ms = 1;
  packet.quaternion_valid = true;
  packet.qx_raw = 0;
  packet.qy_raw = 0;
  packet.qz_raw = 0;
  packet.qw_raw = 10000;  // 1.0
  const auto quat = valid_optional_quaternion(packet);
  EXPECT_TRUE(quat.has_value());
  EXPECT_NEAR(quat->w(), 1.0, 1e-6);
  EXPECT_NEAR(quat->norm(), 1.0, 0.1);
}

TEST(UartProtocol, Crc8SaeJ1850Vector123456789)
{
  const char *s = "123456789";
  EXPECT_EQ(
    sf2::protocol::crc8_sae_j1850(
      std::span<const std::uint8_t>(
        reinterpret_cast<const std::uint8_t *>(s), 9)),
    0x4B);
}

TEST(UartProtocol, ParsesAdV2AndReadsYawSetpointUnsigned)
{
  std::array<std::uint8_t, 58> frame{};
  frame[0] = 0xAD;
  frame[1] = 0x02;
  frame[2] = 58;
  frame[3] = 0x80;
  frame[40] = 0x39;  // yaw_encoder 12345
  frame[41] = 0x30;
  frame[54] = 0x34;  // yaw_setpoint_ecd 0x1234
  frame[55] = 0x12;
  frame[56] = sf2::protocol::crc8_sae_j1850(
    std::span<const std::uint8_t>(frame.data(), 56));
  frame[57] = 0xDA;

  const auto parsed = sf2::protocol::parse_debug_telemetry_packet(frame);
  ASSERT_TRUE(parsed);
  EXPECT_EQ(parsed->version, 0x02);
  EXPECT_EQ(parsed->length, 58);
  EXPECT_EQ(parsed->yaw_encoder, 12345u);
  EXPECT_EQ(parsed->yaw_setpoint_ecd, 0x1234u);
  EXPECT_TRUE(sf2::protocol::debug_telemetry_has_yaw_setpoint(*parsed));
}

TEST(UartProtocol, RejectsAdV1CrcLayoutAndKeepsFfffUnsigned)
{
  std::array<std::uint8_t, 58> v2{};
  v2[0] = 0xAD;
  v2[1] = 0x02;
  v2[2] = 58;
  v2[54] = 0xFF;
  v2[55] = 0x00;
  v2[56] = sf2::protocol::crc8_sae_j1850(
    std::span<const std::uint8_t>(v2.data(), 56));
  v2[57] = 0xDA;
  ASSERT_TRUE(sf2::protocol::parse_debug_telemetry_packet(v2));

  std::array<std::uint8_t, 56> v1{};
  std::copy(v2.begin(), v2.begin() + 54, v1.begin());
  v1[0] = 0xAD;
  v1[1] = 0x01;
  v1[2] = 56;
  v1[54] = sf2::protocol::crc8_sae_j1850(
    std::span<const std::uint8_t>(v1.data(), 54));
  v1[55] = 0xDA;
  EXPECT_FALSE(sf2::protocol::parse_debug_telemetry_packet(v1));

  std::array<std::uint8_t, 58> sentinel = v2;
  sentinel[54] = 0xFF;
  sentinel[55] = 0xFF;
  sentinel[56] = sf2::protocol::crc8_sae_j1850(
    std::span<const std::uint8_t>(sentinel.data(), 56));
  const auto parsed = sf2::protocol::parse_debug_telemetry_packet(sentinel);
  ASSERT_TRUE(parsed);
  EXPECT_EQ(parsed->yaw_setpoint_ecd, 0xFFFFu);
  EXPECT_FALSE(sf2::protocol::debug_telemetry_has_yaw_setpoint(*parsed));
}
