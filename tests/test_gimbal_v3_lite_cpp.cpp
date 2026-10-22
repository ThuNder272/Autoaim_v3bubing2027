#include "protocol/gimbal_v3_lite.hpp"

#include <cmath>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

TEST(GimbalV3LiteCpp, ConvertsGoldenCommandInRadians)
{
  sf2::protocol::AbsoluteAimCommand command;
  command.control_enable = true;
  command.target_valid = true;
  command.reference_time_valid = true;
  command.sequence = 0x1234u;
  command.pose_epoch = 7u;
  command.reference_time_ec_us = 0x01020304u;
  command.yaw_rad = 10.0 * std::numbers::pi / 180.0;
  command.pitch_down_rad = -5.0 * std::numbers::pi / 180.0;

  const auto bytes = sf2::protocol::encode_command(command);
  ASSERT_EQ(bytes.size(), GIMBAL_V3_LITE_COMMAND_FRAME_SIZE);
  EXPECT_EQ(bytes[16], 0x07u);
  EXPECT_EQ(bytes[17], 0xCAu);
  const auto decoded = sf2::protocol::decode_command(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->sequence, 0x1234u);
  EXPECT_NEAR(decoded->yaw_rad, command.yaw_rad, 1e-6);
  EXPECT_NEAR(decoded->pitch_down_rad, command.pitch_down_rad, 1e-6);
}

TEST(GimbalV3LiteCpp, ConvertsInternalPitchDownToFirmwarePitchUp)
{
  sf2::protocol::AbsoluteAimCommand command;
  command.control_enable = true;
  command.target_valid = true;
  command.reference_time_valid = true;
  command.pose_epoch = 1u;
  command.pitch_down_rad = 0.05;

  const auto bytes = sf2::protocol::encode_command(command);
  ASSERT_EQ(bytes.size(), GIMBAL_V3_LITE_COMMAND_FRAME_SIZE);
  gimbal_v3_lite_command_t wire{};
  ASSERT_TRUE(
    gimbal_v3_lite_decode_command(bytes.data(), bytes.size(), &wire));
  EXPECT_EQ(wire.aim_pitch_cdeg, -286);

  const auto decoded = sf2::protocol::decode_command(bytes);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_NEAR(decoded->pitch_down_rad, command.pitch_down_rad, 1e-4);
}

TEST(GimbalV3LiteCpp, NormalizesYawAndRejectsInvalidAngles)
{
  sf2::protocol::AbsoluteAimCommand command;
  command.pose_epoch = 1u;
  command.yaw_rad = 190.0 * std::numbers::pi / 180.0;
  command.pitch_down_rad = 0.0;
  auto decoded = sf2::protocol::decode_command(
    sf2::protocol::encode_command(command));
  ASSERT_TRUE(decoded.has_value());
  EXPECT_NEAR(decoded->yaw_rad, -170.0 * std::numbers::pi / 180.0, 1e-6);

  command.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(sf2::protocol::encode_command(command).empty());
  command.yaw_rad = 0.0;
  command.pitch_down_rad = 181.0 * std::numbers::pi / 180.0;
  EXPECT_TRUE(sf2::protocol::encode_command(command).empty());

  command.pitch_down_rad = 0.0;
  command.yaw_rad = std::numbers::pi;
  decoded = sf2::protocol::decode_command(
    sf2::protocol::encode_command(command));
  ASSERT_TRUE(decoded.has_value());
  EXPECT_NEAR(decoded->yaw_rad, -std::numbers::pi, 1e-6);

  command.yaw_rad = 179.999 * std::numbers::pi / 180.0;
  decoded = sf2::protocol::decode_command(
    sf2::protocol::encode_command(command));
  ASSERT_TRUE(decoded.has_value());
  EXPECT_NEAR(decoded->yaw_rad, -std::numbers::pi, 1e-6);
}

TEST(GimbalV3LiteCpp, RejectsInvalidCommandRelationships)
{
  sf2::protocol::AbsoluteAimCommand command;
  command.pose_epoch = 1u;
  command.control_enable = true;
  command.target_valid = true;
  EXPECT_TRUE(sf2::protocol::encode_command(command).empty());

  command.reference_time_valid = true;
  command.pose_epoch = 0u;
  EXPECT_TRUE(sf2::protocol::encode_command(command).empty());

  command.pose_epoch = 1u;
  command.target_valid = false;
  command.fire_request = true;
  EXPECT_TRUE(sf2::protocol::encode_command(command).empty());
}

TEST(GimbalV3LiteCpp, ValidatesAndNormalizesQ14Pose)
{
  gimbal_v3_lite_pose_t wire{
    GIMBAL_V3_LITE_MODE_TRACK,
    GIMBAL_V3_LITE_STATUS_IMU_VALID | GIMBAL_V3_LITE_STATUS_ZERO_READY,
    9u, 55u, 123456u, 16384, 10, -20, 5, 8u};
  std::vector<std::uint8_t> bytes(GIMBAL_V3_LITE_POSE_FRAME_SIZE);
  ASSERT_EQ(
    gimbal_v3_lite_encode_pose(bytes.data(), bytes.size(), &wire),
    bytes.size());
  const auto pose = sf2::protocol::decode_pose(bytes);
  ASSERT_TRUE(pose.has_value());
  EXPECT_TRUE(pose->attitude_valid);
  EXPECT_EQ(pose->pose_epoch, 9u);
  EXPECT_EQ(pose->ack_command_sequence, 55u);
  EXPECT_NEAR(pose->attitude.norm(), 1.0, 1e-12);

  wire.qw_q14 = 8192;
  wire.qx_q14 = wire.qy_q14 = wire.qz_q14 = 0;
  ASSERT_EQ(
    gimbal_v3_lite_encode_pose(bytes.data(), bytes.size(), &wire),
    bytes.size());
  EXPECT_FALSE(sf2::protocol::decode_pose(bytes).has_value());
}

TEST(GimbalV3LiteCpp, DecodesSyncGoldenValues)
{
  sf2::protocol::LiteSyncRequest request{0x5Au, 0x01020304u};
  const auto request_bytes = sf2::protocol::encode_lite_sync_request(request);
  ASSERT_EQ(request_bytes.size(), 10u);
  EXPECT_EQ(sf2::protocol::decode_lite_sync_request(request_bytes), request);

  sf2::protocol::LiteSyncResponse response{
    0x5Au, 0x01020304u, 0x010206ECu, 0x010207B0u};
  const auto response_bytes = sf2::protocol::encode_lite_sync_response(response);
  ASSERT_EQ(response_bytes.size(), 18u);
  EXPECT_EQ(sf2::protocol::decode_lite_sync_response(response_bytes), response);
}
