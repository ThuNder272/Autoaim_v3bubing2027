#include "gimbal_v3_wire.h"

#include <array>
#include <cstdint>

#include <gtest/gtest.h>

namespace {

constexpr std::array<std::uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> kApprovedReference{
  0xA5,0x5A,0x03,0x01,0x20,0x00,0x34,0x12,0x00,0x00,0x00,0x01,
  0x01,0x00,0x3B,0x00,0x00,0x00,0x02,0x01,0xA0,0x86,0x01,0x00,
  0xB0,0x3C,0xFF,0xFF,0x40,0x0D,0x03,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3D,0x7E,0x0D,0x0A};

}  // namespace

TEST(V3FirmwareProtocol, DecodesApprovedReferenceGoldenVector)
{
  gimbal_v3_reference_t reference{};
  ASSERT_TRUE(gimbal_v3_decode_reference(
    kApprovedReference.data(), kApprovedReference.size(), &reference));

  EXPECT_EQ(reference.pose_epoch, 1u);
  EXPECT_EQ(reference.flags, 0x003Bu);
  EXPECT_EQ(reference.pitch_ref_urad, -50000);
  EXPECT_EQ(reference.yaw_vel_ref_urad_s, 200000);
  EXPECT_EQ(gimbal_v3_crc16_ccitt_false(
              kApprovedReference.data() + 2, kApprovedReference.size() - 6),
            0x7E3Du);

  gimbal_v3_parser_t parser{};
  gimbal_v3_frame_t frame{};
  gimbal_v3_parser_init(&parser);
  for (std::size_t index = 0; index + 1 < kApprovedReference.size(); ++index) {
    EXPECT_FALSE(gimbal_v3_parser_feed_byte(&parser, kApprovedReference[index], &frame));
  }
  ASSERT_TRUE(gimbal_v3_parser_feed_byte(&parser, kApprovedReference.back(), &frame));
  EXPECT_EQ(frame.sequence, 0x1234u);
}

TEST(V3FirmwareProtocol, DecodesValidatedEnvelopeFromWireBytes)
{
  gimbal_v3_envelope_t envelope{};
  ASSERT_TRUE(gimbal_v3_decode_envelope(
    kApprovedReference.data(), kApprovedReference.size(), &envelope));
  EXPECT_EQ(envelope.message_type, GIMBAL_V3_MSG_REFERENCE);
  EXPECT_EQ(envelope.payload_length, GIMBAL_V3_REFERENCE_PAYLOAD_SIZE);
  EXPECT_EQ(envelope.sequence, 0x1234u);
  EXPECT_EQ(envelope.sender_time_us, 0x01000000u);

  auto corrupted = kApprovedReference;
  corrupted[6] ^= 0x01u;
  EXPECT_FALSE(gimbal_v3_decode_envelope(
    corrupted.data(), corrupted.size(), &envelope));
}
