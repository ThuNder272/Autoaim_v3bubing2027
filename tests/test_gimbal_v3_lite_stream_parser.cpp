#include "gimbal_v3_lite_wire.h"

#include <array>
#include <vector>

#include <gtest/gtest.h>

namespace
{
std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> command_frame()
{
  gimbal_v3_lite_command_t command{
    GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE, 9u, 3u, 100u, 25, -30};
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> frame{};
  EXPECT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command),
    frame.size());
  return frame;
}
}

TEST(GimbalV3LiteParser, ReassemblesFragmentedAndConcatenatedFrames)
{
  const auto bytes = command_frame();
  gimbal_v3_lite_parser_t parser{};
  gimbal_v3_lite_parser_init(&parser);
  gimbal_v3_lite_frame_t output{};
  int emitted = 0;
  for (int copy = 0; copy < 2; ++copy) {
    for (const auto byte : bytes) {
      if (gimbal_v3_lite_parser_feed_byte(&parser, byte, &output)) {
        ++emitted;
        EXPECT_EQ(output.message_type, GIMBAL_V3_LITE_MSG_COMMAND);
        EXPECT_EQ(output.size, bytes.size());
      }
    }
  }
  EXPECT_EQ(emitted, 2);
  EXPECT_EQ(parser.frames_ok, 2u);
}

TEST(GimbalV3LiteParser, RecoversAfterNoiseUnknownTypeAndBadCrc)
{
  const auto valid = command_frame();
  auto bad = valid;
  bad[12] ^= 0x80u;
  std::vector<std::uint8_t> stream{0x00, 0xA5, 0x00, 0xA5, 0x5A, 0x7Fu};
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), valid.begin(), valid.end());

  gimbal_v3_lite_parser_t parser{};
  gimbal_v3_lite_parser_init(&parser);
  gimbal_v3_lite_frame_t output{};
  int emitted = 0;
  for (const auto byte : stream) {
    emitted += gimbal_v3_lite_parser_feed_byte(&parser, byte, &output) ? 1 : 0;
  }
  EXPECT_EQ(emitted, 1);
  EXPECT_EQ(parser.frames_ok, 1u);
  EXPECT_GE(parser.type_errors, 1u);
  EXPECT_GE(parser.crc_errors, 1u);
}

TEST(GimbalV3LiteParser, PayloadHeaderBytesDoNotTruncateFrame)
{
  gimbal_v3_lite_command_t command{
    GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE, 0x5AA5u, 2u, 0x5AA5A55Au, 10, 20};
  std::array<std::uint8_t, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE> frame{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_command(frame.data(), frame.size(), &command),
    frame.size());

  gimbal_v3_lite_parser_t parser{};
  gimbal_v3_lite_parser_init(&parser);
  gimbal_v3_lite_frame_t output{};
  bool emitted = false;
  for (const auto byte : frame) {
    emitted = gimbal_v3_lite_parser_feed_byte(&parser, byte, &output) || emitted;
  }
  EXPECT_TRUE(emitted);
  EXPECT_EQ(output.size, frame.size());
}

TEST(GimbalV3LiteParser, RecoversAFrameWhoseHeaderWasBufferedInsideBadCandidate)
{
  const auto valid = command_frame();
  std::vector<std::uint8_t> stream{
    GIMBAL_V3_LITE_SOF0, GIMBAL_V3_LITE_SOF1,
    GIMBAL_V3_LITE_MSG_COMMAND, 0x00};
  stream.insert(stream.end(), valid.begin(), valid.end());

  gimbal_v3_lite_parser_t parser{};
  gimbal_v3_lite_parser_init(&parser);
  gimbal_v3_lite_frame_t output{};
  int emitted = 0;
  for (const auto byte : stream) {
    if (gimbal_v3_lite_parser_feed_byte(&parser, byte, &output)) {
      ++emitted;
    }
  }

  EXPECT_EQ(parser.crc_errors, 1u);
  EXPECT_EQ(emitted, 1);
  EXPECT_EQ(output.size, valid.size());
  EXPECT_EQ(
    std::vector<std::uint8_t>(
      output.bytes, output.bytes + output.size),
    std::vector<std::uint8_t>(valid.begin(), valid.end()));
}

TEST(GimbalV3LiteParser, PreservesSuffixAfterRecoveringShortNestedFrame)
{
  const auto command = command_frame();
  const gimbal_v3_lite_sync_request_t request{7u, 123456u};
  std::array<std::uint8_t, GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE> sync{};
  ASSERT_EQ(
    gimbal_v3_lite_encode_sync_request(sync.data(), sync.size(), &request),
    sync.size());

  std::vector<std::uint8_t> stream{
    GIMBAL_V3_LITE_SOF0, GIMBAL_V3_LITE_SOF1,
    GIMBAL_V3_LITE_MSG_POSE};
  stream.insert(stream.end(), sync.begin(), sync.end());
  stream.insert(stream.end(), command.begin(), command.begin() + 11);
  ASSERT_EQ(stream.size(), GIMBAL_V3_LITE_POSE_FRAME_SIZE);
  stream.insert(stream.end(), command.begin() + 11, command.end());

  gimbal_v3_lite_parser_t parser{};
  gimbal_v3_lite_parser_init(&parser);
  gimbal_v3_lite_frame_t output{};
  std::vector<std::uint8_t> emitted_types;
  for (const auto byte : stream) {
    if (gimbal_v3_lite_parser_feed_byte(&parser, byte, &output)) {
      emitted_types.push_back(output.message_type);
    }
  }

  EXPECT_EQ(
    emitted_types,
    (std::vector<std::uint8_t>{
      GIMBAL_V3_LITE_MSG_SYNC_REQUEST,
      GIMBAL_V3_LITE_MSG_COMMAND}));
}
