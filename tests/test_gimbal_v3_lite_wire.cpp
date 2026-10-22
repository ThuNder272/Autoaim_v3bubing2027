#include "gimbal_v3_lite_wire.h"

#include <array>
#include <cstdint>

#include <gtest/gtest.h>

TEST(GimbalV3LiteWire, HasSpecifiedFixedFrameSizes)
{
  EXPECT_EQ(GIMBAL_V3_LITE_COMMAND_FRAME_SIZE, 18u);
  EXPECT_EQ(GIMBAL_V3_LITE_POSE_FRAME_SIZE, 24u);
  EXPECT_EQ(GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE, 10u);
  EXPECT_EQ(GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE, 18u);
}

TEST(GimbalV3LiteWire, EncodesAndDecodesGoldenCommand)
{
  const gimbal_v3_lite_command_t input{
    0x0Bu, 0x1234u, 7u, 0x01020304u, 1000, -500};
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &input),
    frame.size());
  const std::array<std::uint8_t, 18> golden{
    0xA5,0x5A,0x01,0x0B,0x34,0x12,0x07,0x00,0x04,
    0x03,0x02,0x01,0xE8,0x03,0x0C,0xFE,0x9F,0x4E};
  EXPECT_EQ(frame, golden);

  gimbal_v3_lite_command_t output{};
  ASSERT_TRUE(gimbal_v3_lite_decode_command(frame.data(), frame.size(), &output));
  EXPECT_EQ(output.flags, input.flags);
  EXPECT_EQ(output.command_sequence, input.command_sequence);
  EXPECT_EQ(output.pose_epoch, input.pose_epoch);
  EXPECT_EQ(output.reference_time_ec_us, input.reference_time_ec_us);
  EXPECT_EQ(output.aim_yaw_cdeg, input.aim_yaw_cdeg);
  EXPECT_EQ(output.aim_pitch_cdeg, input.aim_pitch_cdeg);
}

TEST(GimbalV3LiteWire, MatchesFirmwareAcceptanceGoldenFrames)
{
  const gimbal_v3_lite_command_t command{
    0x0Bu, 1u, 1u, 1234567u, 1000, 0};
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> command_frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_command(
      command_frame.data(), command_frame.size(), &command),
    command_frame.size());
  const std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> command_golden{
    0xA5, 0x5A, 0x01, 0x0B, 0x01, 0x00, 0x01, 0x00, 0x87,
    0xD6, 0x12, 0x00, 0xE8, 0x03, 0x00, 0x00, 0xAB, 0x69};
  EXPECT_EQ(command_frame, command_golden);
  EXPECT_EQ(
    gimbal_v3_lite_crc16_ccitt_false(
      command_frame.data() + 2u, command_frame.size() - 4u),
    0x69ABu);

  const gimbal_v3_lite_sync_request_t request{1u, 1234567u};
  std::array<std::uint8_t, GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE> request_frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_sync_request(
      request_frame.data(), request_frame.size(), &request),
    request_frame.size());
  const std::array<std::uint8_t, GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE> request_golden{
    0xA5, 0x5A, 0x02, 0x01, 0x87, 0xD6, 0x12, 0x00, 0x31, 0x11};
  EXPECT_EQ(request_frame, request_golden);
  EXPECT_EQ(
    gimbal_v3_lite_crc16_ccitt_false(
      request_frame.data() + 2u, request_frame.size() - 4u),
    0x1131u);
}

TEST(GimbalV3LiteWire, EncodesGoldenPoseAndSyncFrames)
{
  const gimbal_v3_lite_pose_t pose{
    2u, 0x0Fu, 7u, 0x1234u, 0x11223344u,
    16384, 0, 0, 0, 8u};
  std::array<std::uint8_t, GIMBAL_V3_LITE_POSE_FRAME_SIZE> pose_frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_pose(pose_frame.data(), pose_frame.size(), &pose),
    pose_frame.size());
  const std::array<std::uint8_t, 24> pose_golden{
    0xA5,0x5A,0x81,0x02,0x0F,0x07,0x34,0x12,
    0x44,0x33,0x22,0x11,0x00,0x40,0x00,0x00,
    0x00,0x00,0x00,0x00,0x08,0x00,0x49,0x81};
  EXPECT_EQ(pose_frame, pose_golden);

  const gimbal_v3_lite_sync_request_t request{0x5Au, 0x01020304u};
  std::array<std::uint8_t, GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE> request_frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_sync_request(
      request_frame.data(), request_frame.size(), &request),
    request_frame.size());
  const std::array<std::uint8_t, 10> request_golden{
    0xA5,0x5A,0x02,0x5A,0x04,0x03,0x02,0x01,0x2E,0x33};
  EXPECT_EQ(request_frame, request_golden);

  const gimbal_v3_lite_sync_response_t response{
    0x5Au, 0x01020304u, 0x010206ECu, 0x010207B0u};
  std::array<std::uint8_t, GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE> response_frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_sync_response(
      response_frame.data(), response_frame.size(), &response),
    response_frame.size());
  const std::array<std::uint8_t, 18> response_golden{
    0xA5,0x5A,0x83,0x5A,0x04,0x03,0x02,0x01,0xEC,
    0x06,0x02,0x01,0xB0,0x07,0x02,0x01,0x70,0x1D};
  EXPECT_EQ(response_frame, response_golden);
}

TEST(GimbalV3LiteWire, RejectsBadCrcReservedFlagsAndMode)
{
  gimbal_v3_lite_command_t command{0x10u, 1u, 1u, 0u, 0, 0};
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> frame{};
  EXPECT_EQ(gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command), 0u);

  command.flags = GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE;
  ASSERT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command),
    frame.size());
  frame[7] = 1u;
  EXPECT_FALSE(gimbal_v3_lite_decode_command(frame.data(), frame.size(), &command));

  gimbal_v3_lite_pose_t pose{5u, 0u, 1u, 0u, 0u, 16384, 0, 0, 0, 0xFFFFu};
  std::array<std::uint8_t, GIMBAL_V3_LITE_POSE_FRAME_SIZE> pose_frame{};
  EXPECT_EQ(gimbal_v3_lite_encode_pose(pose_frame.data(), pose_frame.size(), &pose), 0u);

  pose.control_mode = GIMBAL_V3_LITE_MODE_SCAN;
  ASSERT_EQ(
    gimbal_v3_lite_encode_pose(pose_frame.data(), pose_frame.size(), &pose),
    pose_frame.size());
  pose_frame[3] = 5u;
  const auto pose_crc = gimbal_v3_lite_crc16_ccitt_false(
    pose_frame.data() + 2u, pose_frame.size() - 4u);
  pose_frame[pose_frame.size() - 2u] = static_cast<std::uint8_t>(pose_crc);
  pose_frame[pose_frame.size() - 1u] = static_cast<std::uint8_t>(pose_crc >> 8);
  EXPECT_FALSE(
    gimbal_v3_lite_decode_pose(pose_frame.data(), pose_frame.size(), &pose));
}

TEST(GimbalV3LiteWire, AcceptsScanPoseWithoutNormalizingItsMode)
{
  const gimbal_v3_lite_pose_t scan_pose{
    4u,
    GIMBAL_V3_LITE_STATUS_IMU_VALID |
      GIMBAL_V3_LITE_STATUS_ZERO_READY |
      GIMBAL_V3_LITE_STATUS_AUTO_ENABLED,
    7u, 123u, 456789u, 16384, 0, 0, 0, 0xFFFFu};
  std::array<std::uint8_t, GIMBAL_V3_LITE_POSE_FRAME_SIZE> frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_pose(frame.data(), frame.size(), &scan_pose),
    frame.size());

  gimbal_v3_lite_pose_t decoded{};
  ASSERT_TRUE(
    gimbal_v3_lite_decode_pose(frame.data(), frame.size(), &decoded));
  EXPECT_EQ(decoded.control_mode, 4u);
  EXPECT_EQ(decoded.pose_epoch, scan_pose.pose_epoch);
  EXPECT_EQ(decoded.sample_time_ec_us, scan_pose.sample_time_ec_us);
}

TEST(GimbalV3LiteWire, RejectsCommandsTheFirmwareWouldSilentlyDrop)
{
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> frame{};
  const auto untouched = frame;
  gimbal_v3_lite_command_t command{
    GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE |
      GIMBAL_V3_LITE_FLAG_TARGET_VALID,
    1u, 1u, 123u, 0, 0};

  EXPECT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command), 0u);
  EXPECT_EQ(frame, untouched);

  command.flags |= GIMBAL_V3_LITE_FLAG_REFERENCE_TIME_VALID;
  command.pose_epoch = 0u;
  EXPECT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command), 0u);
  EXPECT_EQ(frame, untouched);

  command.pose_epoch = 1u;
  command.aim_yaw_cdeg = 18000;
  EXPECT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command), 0u);
  EXPECT_EQ(frame, untouched);

  command.aim_yaw_cdeg = 0;
  command.flags =
    GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE |
    GIMBAL_V3_LITE_FLAG_FIRE_REQUEST;
  EXPECT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command), 0u);
  EXPECT_EQ(frame, untouched);
}

TEST(GimbalV3LiteWire, FailedCommandDecodeLeavesOutputUntouched)
{
  const gimbal_v3_lite_command_t valid{
    GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE, 1u, 1u, 123u, 0, 0};
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &valid),
    frame.size());
  frame[3] |= GIMBAL_V3_LITE_FLAG_TARGET_VALID;
  const auto crc = gimbal_v3_lite_crc16_ccitt_false(
    frame.data() + 2u, frame.size() - 4u);
  frame[frame.size() - 2u] = static_cast<std::uint8_t>(crc);
  frame[frame.size() - 1u] = static_cast<std::uint8_t>(crc >> 8);

  gimbal_v3_lite_command_t output{
    0xA5u, 0x1234u, 0x5Au, 0x01020304u, -123, 456};
  const auto untouched = output;
  EXPECT_FALSE(
    gimbal_v3_lite_decode_command(frame.data(), frame.size(), &output));
  EXPECT_EQ(output.flags, untouched.flags);
  EXPECT_EQ(output.command_sequence, untouched.command_sequence);
  EXPECT_EQ(output.pose_epoch, untouched.pose_epoch);
  EXPECT_EQ(output.reference_time_ec_us, untouched.reference_time_ec_us);
  EXPECT_EQ(output.aim_yaw_cdeg, untouched.aim_yaw_cdeg);
  EXPECT_EQ(output.aim_pitch_cdeg, untouched.aim_pitch_cdeg);
}
