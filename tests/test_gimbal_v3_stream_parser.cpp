#include "gimbal_v3_wire.h"

#include <array>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

namespace {

uint16_t independent_crc16_ccitt_false(const uint8_t* bytes, size_t size)
{
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(bytes[i]) << 8;
    for (unsigned bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) != 0u ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

template <size_t N>
void update_crc(std::array<uint8_t, N>* frame)
{
  const uint16_t crc = independent_crc16_ccitt_false(frame->data() + 2, N - 6u);
  (*frame)[N - 4u] = static_cast<uint8_t>(crc);
  (*frame)[N - 3u] = static_cast<uint8_t>(crc >> 8);
}

std::array<uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> state_frame_with_payload_sof()
{
  std::array<uint8_t, GIMBAL_V3_STATE_FRAME_SIZE> frame{
    0xA5,0x5A,0x03,0x81,0x2C,0x00,0x57,0x13,0x88,0x77,0x66,0x55,
    0x34,0x12,0x02,0x00,0x55,0x0A,0x89,0x67,0xDE,0xBC,0x00,0x00,
    0x40,0x30,0x20,0x10,0x00,0xC0,0x00,0x40,0xFF,0xFF,0x01,0x00,
    0x04,0x03,0x02,0x01,0xB0,0x3C,0xFF,0xFF,0xA0,0x86,0x01,0x00,
    0x60,0x79,0xFE,0xFF,0x22,0x11,0x44,0x33,0x11,0xA8,0x0D,0x0A};
  frame[24] = 0xA5;  // Payload byte, not a framing boundary.
  update_crc(&frame);
  return frame;
}

std::array<uint8_t, GIMBAL_V3_TELEMETRY_FRAME_SIZE> telemetry_frame()
{
  return {
    0xA5,0x5A,0x03,0x82,0x2C,0x00,0x68,0x24,0x0D,0x0C,0x0B,0x0A,
    0x04,0x03,0x02,0x01,0xFE,0xFF,0xFF,0xFF,0xA0,0x86,0x01,0x00,
    0x60,0x79,0xFE,0xFF,0x00,0x00,0x00,0x80,0xFF,0xFF,0xFF,0x7F,
    0x18,0xFC,0xE8,0x03,0x55,0xAA,0x2E,0xFB,0x22,0x11,0x44,0x33,
    0x66,0x55,0x88,0x77,0xAA,0x99,0xCC,0xBB,0x09,0x19,0x0D,0x0A};
}

template <typename Bytes>
void append(std::vector<uint8_t>* stream, const Bytes& bytes)
{
  stream->insert(stream->end(), bytes.begin(), bytes.end());
}

std::vector<gimbal_v3_frame_t> feed_one_byte_at_a_time(gimbal_v3_parser_t* parser,
                                                        const std::vector<uint8_t>& stream)
{
  std::vector<gimbal_v3_frame_t> frames;
  for (const uint8_t byte : stream) {
    gimbal_v3_frame_t frame{};
    if (gimbal_v3_parser_feed_byte(parser, byte, &frame)) {
      frames.push_back(frame);
    }
  }
  return frames;
}

}  // namespace

TEST(GimbalV3StreamParser, EmitsConcatenatedFramesFromNoisyOneByteStream)
{
  // A parser that mistakes a payload A5 for SOF loses the first frame.
  const auto state = state_frame_with_payload_sof();
  const auto telemetry = telemetry_frame();
  const std::array<uint8_t, 7> noise{0x00, 0xA5, 0x11, 0x5A, 0xFF, 0xA5, 0x00};
  std::vector<uint8_t> stream(noise.begin(), noise.end());
  append(&stream, state);
  append(&stream, telemetry);

  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto frames = feed_one_byte_at_a_time(&parser, stream);

  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].message_type, GIMBAL_V3_MSG_STATE);
  EXPECT_EQ(frames[0].sequence, 0x1357u);
  EXPECT_EQ(frames[0].size, GIMBAL_V3_STATE_FRAME_SIZE);
  EXPECT_EQ(frames[1].message_type, GIMBAL_V3_MSG_TELEMETRY);
  EXPECT_EQ(frames[1].sequence, 0x2468u);
  EXPECT_EQ(frames[1].size, GIMBAL_V3_TELEMETRY_FRAME_SIZE);
  EXPECT_EQ(parser.frames_ok, 2u);
  EXPECT_EQ(parser.length_errors, 0u);
  EXPECT_EQ(parser.crc_errors, 0u);
}

TEST(GimbalV3StreamParser, RecoversFromBadLengthCrcAndOverlappingSof)
{
  // A bad header ending in A5 must donate that byte to the following SOF.
  const auto state = state_frame_with_payload_sof();
  auto crc_corrupted = telemetry_frame();
  crc_corrupted[20] ^= 0x01u;
  const auto telemetry = telemetry_frame();
  const std::array<uint8_t, 12> oversized_header{
    0xA5, 0x5A, 0x03, 0x81, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA5};
  std::vector<uint8_t> stream(oversized_header.begin(), oversized_header.end());
  stream.insert(stream.end(), state.begin() + 1, state.end());
  append(&stream, crc_corrupted);
  append(&stream, telemetry);

  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto frames = feed_one_byte_at_a_time(&parser, stream);

  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].message_type, GIMBAL_V3_MSG_STATE);
  EXPECT_EQ(frames[1].message_type, GIMBAL_V3_MSG_TELEMETRY);
  EXPECT_EQ(parser.frames_ok, 2u);
  EXPECT_EQ(parser.length_errors, 1u);
  EXPECT_EQ(parser.crc_errors, 1u);
}

TEST(GimbalV3StreamParser, RejectsBadTailAndUsesItsTrailingSofForRecovery)
{
  // Accepting an altered tail would allow an incomplete frame to reach consumers.
  auto malformed = state_frame_with_payload_sof();
  const auto telemetry = telemetry_frame();
  malformed.back() = GIMBAL_V3_SOF0;
  std::vector<uint8_t> stream(malformed.begin(), malformed.end());
  stream.insert(stream.end(), telemetry.begin() + 1, telemetry.end());

  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto frames = feed_one_byte_at_a_time(&parser, stream);

  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].message_type, GIMBAL_V3_MSG_TELEMETRY);
  EXPECT_EQ(parser.frames_ok, 1u);
  EXPECT_EQ(parser.tail_errors, 1u);
}

TEST(GimbalV3StreamParser, RejectsBadVersionAndRecoversAtTheNextSof)
{
  // Releasing a different protocol version would bypass the typed wire contract.
  auto malformed = state_frame_with_payload_sof();
  const auto telemetry = telemetry_frame();
  malformed[2] = 0x04;
  malformed[11] = GIMBAL_V3_SOF0;
  std::vector<uint8_t> stream(malformed.begin(), malformed.begin() + 12);
  stream.insert(stream.end(), telemetry.begin() + 1, telemetry.end());

  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto frames = feed_one_byte_at_a_time(&parser, stream);

  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].message_type, GIMBAL_V3_MSG_TELEMETRY);
  EXPECT_EQ(parser.version_errors, 1u);
}

TEST(GimbalV3StreamParser, ClassifiesSixteenBitSequenceOrderAcrossWrap)
{
  // Reversing the modular subtraction or accepting delta zero breaks control ordering.
  EXPECT_TRUE(gimbal_v3_sequence_is_newer(0u, 0xFFFFu));
  EXPECT_TRUE(gimbal_v3_sequence_is_newer(101u, 100u));
  EXPECT_FALSE(gimbal_v3_sequence_is_newer(100u, 100u));
  EXPECT_FALSE(gimbal_v3_sequence_is_newer(99u, 100u));
  EXPECT_FALSE(gimbal_v3_sequence_is_newer(0x8000u, 0u));
}
