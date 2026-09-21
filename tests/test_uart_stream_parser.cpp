#include <array>
#include <cstdint>
#include <span>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "protocol/ec_uart_stream_parser.hpp"

using sf2::protocol::EcUartStreamParser;
using sf2::protocol::LatencyEchoPacket;
using sf2::protocol::LegacyFeedbackPacket;

namespace
{

std::array<std::uint8_t, 8> make_legacy_packet(
  std::uint8_t mode = 2, std::uint8_t shoot = 1, std::uint16_t yaw_raw = 0x8000,
  std::uint16_t pitch_raw = 0x8000)
{
  return {
    0xAA, mode, static_cast<std::uint8_t>(yaw_raw & 0xFF),
    static_cast<std::uint8_t>((yaw_raw >> 8) & 0xFF),
    static_cast<std::uint8_t>(pitch_raw & 0xFF),
    static_cast<std::uint8_t>((pitch_raw >> 8) & 0xFF), shoot, 0xBB};
}

std::array<std::uint8_t, 16> make_latency_packet(std::uint32_t timestamp_ms = 0x01020304u)
{
  return {
    0xAC, 0x01,
    static_cast<std::uint8_t>(timestamp_ms & 0xFF),
    static_cast<std::uint8_t>((timestamp_ms >> 8) & 0xFF),
    static_cast<std::uint8_t>((timestamp_ms >> 16) & 0xFF),
    static_cast<std::uint8_t>((timestamp_ms >> 24) & 0xFF),
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCA};
}

}  // namespace

TEST(UartStreamParser, ReassemblesFragmentedLegacyFrame)
{
  const auto packet = make_legacy_packet();
  EcUartStreamParser parser;
  parser.append(std::span<const std::uint8_t>(packet.data(), 4));
  EXPECT_TRUE(parser.take_frames().empty());
  parser.append(std::span<const std::uint8_t>(packet.data() + 4, packet.size() - 4));
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  ASSERT_TRUE(std::holds_alternative<LegacyFeedbackPacket>(frames[0]));
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).mode, 2);
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).shoot, 1);
}

TEST(UartStreamParser, ParsesConcatenatedFrames)
{
  const auto legacy = make_legacy_packet(3, 0);
  const auto latency = make_latency_packet(0xA1B2C3D4u);
  std::vector<std::uint8_t> stream;
  stream.insert(stream.end(), legacy.begin(), legacy.end());
  stream.insert(stream.end(), latency.begin(), latency.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 2u);
  ASSERT_TRUE(std::holds_alternative<LegacyFeedbackPacket>(frames[0]));
  ASSERT_TRUE(std::holds_alternative<LatencyEchoPacket>(frames[1]));
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).mode, 3);
  EXPECT_EQ(std::get<LatencyEchoPacket>(frames[1]).echoed_timestamp_ms, 0xA1B2C3D4u);
}

TEST(UartStreamParser, DiscardsNoisePrefixAndCountsBytes)
{
  const auto packet = make_legacy_packet();
  std::vector<std::uint8_t> stream{0x99, 0x11, 0x22};
  stream.insert(stream.end(), packet.begin(), packet.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(parser.stats().noise_bytes, 3u);
}

TEST(UartStreamParser, RecoversAfterMalformedLegacyTail)
{
  const auto bad = std::array<std::uint8_t, 8>{0xAA, 1, 0, 0, 0, 0, 0, 0xBC};
  const auto good = make_legacy_packet(4, 1);

  std::vector<std::uint8_t> stream;
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), good.begin(), good.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).mode, 4);
  EXPECT_EQ(parser.stats().legacy_invalid_frames, 1u);
  EXPECT_EQ(parser.stats().noise_bytes, bad.size());
}

TEST(UartStreamParser, RecoversAfterMalformedLatencyVersionOrTail)
{
  const auto bad_version = std::array<std::uint8_t, 16>{
    0xAC, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCA};
  const auto bad_tail = std::array<std::uint8_t, 16>{
    0xAC, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xCB};
  const auto good = make_latency_packet(0x01020304u);

  std::vector<std::uint8_t> stream;
  stream.insert(stream.end(), bad_version.begin(), bad_version.end());
  stream.insert(stream.end(), bad_tail.begin(), bad_tail.end());
  stream.insert(stream.end(), good.begin(), good.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(std::get<LatencyEchoPacket>(frames[0]).echoed_timestamp_ms, 0x01020304u);
  EXPECT_EQ(parser.stats().latency_invalid_frames, 2u);
  EXPECT_EQ(parser.stats().noise_bytes, bad_version.size() + bad_tail.size());
}

TEST(UartStreamParser, ParsesMixedLegacyAndLatencyInOneChunk)
{
  const auto legacy = make_legacy_packet(5, 0);
  const auto latency = make_latency_packet(0xDEADBEEFu);
  std::vector<std::uint8_t> stream{0x55};
  stream.insert(stream.end(), legacy.begin(), legacy.end());
  stream.insert(stream.end(), latency.begin(), latency.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(parser.stats().noise_bytes, 1u);
  EXPECT_EQ(parser.stats().legacy_valid_frames, 1u);
  EXPECT_EQ(parser.stats().latency_valid_frames, 1u);
}

TEST(UartStreamParser, BoundsBufferAndRecoversOnNextValidFrame)
{
  EcUartStreamParser parser;
  std::vector<std::uint8_t> junk(EcUartStreamParser::kMaxBufferSize + 128, 0x77);
  parser.append(junk);
  EXPECT_LE(parser.stats().buffered_bytes, EcUartStreamParser::kMaxBufferSize);
  EXPECT_GE(parser.stats().noise_bytes, junk.size() - EcUartStreamParser::kMaxBufferSize);

  const auto packet = make_legacy_packet(7, 1);
  parser.append(packet);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).mode, 7);
  EXPECT_LE(parser.stats().buffered_bytes, EcUartStreamParser::kMaxBufferSize);
}

TEST(UartStreamParser, RetainsIncompleteCandidateAcrossAppends)
{
  const auto packet = make_latency_packet();
  EcUartStreamParser parser;
  parser.append(std::span<const std::uint8_t>(packet.data(), 10));
  EXPECT_TRUE(parser.take_frames().empty());
  EXPECT_GT(parser.stats().buffered_bytes, 0u);
  parser.append(std::span<const std::uint8_t>(packet.data() + 10, packet.size() - 10));
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(std::get<LatencyEchoPacket>(frames[0]).echoed_timestamp_ms, 0x01020304u);
}

TEST(UartStreamParser, DoesNotSplitLegacyFrameOnPayloadSofBytes)
{
  const std::array<std::uint8_t, 8> packet{0xAA, 0x06, 0xAA, 0xAC, 0xAA, 0xAC, 0x01, 0xBB};
  std::vector<std::uint8_t> stream{0x55};
  stream.insert(stream.end(), packet.begin(), packet.end());
  stream.insert(stream.end(), packet.begin(), packet.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 2u);
  ASSERT_TRUE(std::holds_alternative<LegacyFeedbackPacket>(frames[0]));
  ASSERT_TRUE(std::holds_alternative<LegacyFeedbackPacket>(frames[1]));
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).mode, 0x06);
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).yaw_raw, 0xACAA);
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[0]).pitch_raw, 0xACAA);
  EXPECT_EQ(std::get<LegacyFeedbackPacket>(frames[1]).mode, 0x06);
}

TEST(UartStreamParser, DoesNotSplitLatencyFrameOnPayloadSofBytes)
{
  const std::array<std::uint8_t, 16> packet{
    0xAC, 0x01, 0xAA, 0xAC, 0xAA, 0xAC, 0xAA, 0xAC, 0xAA, 0xAC, 0xAA, 0xAC, 0xAA, 0xAC, 0x01, 0xCA};
  std::vector<std::uint8_t> stream;
  stream.insert(stream.end(), packet.begin(), packet.end());
  stream.insert(stream.end(), packet.begin(), packet.end());

  EcUartStreamParser parser;
  parser.append(stream);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 2u);
  ASSERT_TRUE(std::holds_alternative<LatencyEchoPacket>(frames[0]));
  ASSERT_TRUE(std::holds_alternative<LatencyEchoPacket>(frames[1]));
  EXPECT_EQ(std::get<LatencyEchoPacket>(frames[0]).echoed_timestamp_ms, 0xACAAACAAu);
  EXPECT_TRUE(std::get<LatencyEchoPacket>(frames[0]).quaternion_valid);
  EXPECT_EQ(std::get<LatencyEchoPacket>(frames[1]).echoed_timestamp_ms, 0xACAAACAAu);
}

TEST(UartStreamParser, PreservesTailIncompleteCandidateWhenPrefixNoiseOverflows)
{
  EcUartStreamParser parser;
  const auto packet = make_latency_packet(0xCAFEBABEu);

  std::vector<std::uint8_t> prefix(EcUartStreamParser::kMaxBufferSize - 4, 0x77);
  parser.append(prefix);
  parser.append(std::span<const std::uint8_t>(packet.data(), 10));
  EXPECT_LE(parser.stats().buffered_bytes, EcUartStreamParser::kMaxBufferSize);

  parser.append(std::span<const std::uint8_t>(packet.data() + 10, packet.size() - 10));
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(std::get<LatencyEchoPacket>(frames[0]).echoed_timestamp_ms, 0xCAFEBABEu);
}

TEST(UartStreamParser, DropsHeadIncompleteCandidateWhenNonContiguousCompletionImpossible)
{
  EcUartStreamParser parser;
  const auto packet = make_legacy_packet(0x08, 1);

  parser.append(std::span<const std::uint8_t>(packet.data(), 4));
  std::vector<std::uint8_t> noise(EcUartStreamParser::kMaxBufferSize, 0x66);
  parser.append(noise);
  parser.append(std::span<const std::uint8_t>(packet.data() + 4, packet.size() - 4));

  const auto frames = parser.take_frames();
  EXPECT_TRUE(frames.empty());
  EXPECT_GE(parser.stats().noise_bytes, EcUartStreamParser::kMaxBufferSize);
}

namespace
{

std::array<std::uint8_t, 58> make_ad_v2(
  std::uint16_t encoder, std::uint16_t setpoint, std::uint16_t seq = 1)
{
  std::array<std::uint8_t, 58> frame{};
  frame[0] = 0xAD;
  frame[1] = 0x02;
  frame[2] = 58;
  frame[3] = 0x80;
  frame[4] = static_cast<std::uint8_t>(seq & 0xFF);
  frame[5] = static_cast<std::uint8_t>((seq >> 8) & 0xFF);
  frame[40] = static_cast<std::uint8_t>(encoder & 0xFF);
  frame[41] = static_cast<std::uint8_t>((encoder >> 8) & 0xFF);
  frame[54] = static_cast<std::uint8_t>(setpoint & 0xFF);
  frame[55] = static_cast<std::uint8_t>((setpoint >> 8) & 0xFF);
  frame[56] = sf2::protocol::crc8_sae_j1850(
    std::span<const std::uint8_t>(frame.data(), 56));
  frame[57] = 0xDA;
  return frame;
}

}  // namespace

TEST(UartStreamParser, ParsesAdV2AndRejectsAdV1WithoutSilentParse)
{
  const auto v2 = make_ad_v2(0x2000, 0x1234, 9);
  std::array<std::uint8_t, 56> v1{};
  v1[0] = 0xAD;
  v1[1] = 0x01;
  v1[2] = 56;
  v1[55] = 0xDA;

  EcUartStreamParser parser;
  parser.append(v1);
  parser.append(v2);
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  ASSERT_TRUE(std::holds_alternative<sf2::protocol::DebugTelemetryPacket>(frames[0]));
  EXPECT_EQ(std::get<sf2::protocol::DebugTelemetryPacket>(frames[0]).telemetry_sequence, 9u);
  EXPECT_EQ(std::get<sf2::protocol::DebugTelemetryPacket>(frames[0]).yaw_setpoint_ecd, 0x1234u);
  EXPECT_GE(parser.stats().debug_invalid_frames, 1u);
}

TEST(UartStreamParser, ReassemblesFragmentedAdV2AndRecoversAfterBadCrc)
{
  auto good = make_ad_v2(0x1111, 0x2222, 2);
  auto bad = good;
  bad[56] ^= 0xFF;
  std::vector<std::uint8_t> stream{0x00};
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), good.begin(), good.end());

  EcUartStreamParser parser;
  parser.append(std::span<const std::uint8_t>(stream.data(), 10));
  EXPECT_TRUE(parser.take_frames().empty());
  parser.append(std::span<const std::uint8_t>(stream.data() + 10, stream.size() - 10));
  const auto frames = parser.take_frames();
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(std::get<sf2::protocol::DebugTelemetryPacket>(frames[0]).telemetry_sequence, 2u);
  EXPECT_GE(parser.stats().debug_invalid_frames, 1u);
}
