#include "V3CommandMailbox.h"

#include <array>
#include <cstdint>

#include <gtest/gtest.h>

namespace {

gimbal_v3_reference_t reference_for_epoch(std::uint16_t pose_epoch)
{
  gimbal_v3_reference_t reference{};
  reference.pose_epoch = pose_epoch;
  reference.flags = 0x003Bu;
  reference.reference_time_ec_us = 0x01020000u;
  reference.yaw_ref_urad = 100000;
  reference.pitch_ref_urad = -50000;
  reference.yaw_vel_ref_urad_s = 200000;
  return reference;
}

gimbal_v3_frame_t encode_and_parse(
  std::uint16_t sequence, const gimbal_v3_reference_t& reference)
{
  std::array<std::uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> bytes{};
  EXPECT_EQ(gimbal_v3_encode_reference(
              bytes.data(), bytes.size(), sequence, 0x01000000u, &reference),
            bytes.size());

  gimbal_v3_parser_t parser{};
  gimbal_v3_frame_t frame{};
  gimbal_v3_parser_init(&parser);
  for (std::uint8_t byte : bytes) {
    (void)gimbal_v3_parser_feed_byte(&parser, byte, &frame);
  }
  EXPECT_EQ(parser.frames_ok, 1u);
  return frame;
}

void write_crc(gimbal_v3_frame_t* frame)
{
  const std::uint16_t crc =
    gimbal_v3_crc16_ccitt_false(frame->bytes + 2, frame->size - 6);
  frame->bytes[frame->size - 4] = static_cast<std::uint8_t>(crc);
  frame->bytes[frame->size - 3] = static_cast<std::uint8_t>(crc >> 8);
}

}  // namespace

TEST(V3CommandMailbox, PublishesValidAndRejectsDuplicateOlderSequenceAndOldEpoch)
{
  v3_command_mailbox_t mailbox{};
  v3_command_mailbox_init(&mailbox, 7u);
  v3_command_snapshot_t snapshot{};
  EXPECT_FALSE(v3_command_mailbox_snapshot(&mailbox, &snapshot));

  const gimbal_v3_frame_t frame = encode_and_parse(100u, reference_for_epoch(7u));
  const gimbal_v3_frame_t duplicate = frame;
  const gimbal_v3_frame_t older = encode_and_parse(99u, reference_for_epoch(7u));
  const gimbal_v3_frame_t old_epoch_frame =
    encode_and_parse(101u, reference_for_epoch(6u));

  EXPECT_TRUE(v3_command_mailbox_publish(&mailbox, &frame, 1000u));
  EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &duplicate, 1100u));
  EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &older, 1150u));
  EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &old_epoch_frame, 1200u));

  ASSERT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
  EXPECT_EQ(snapshot.sequence, frame.sequence);
  EXPECT_EQ(snapshot.received_at_us, 1000u);
  EXPECT_EQ(snapshot.sender_time_us, frame.sender_time_us);
  EXPECT_EQ(snapshot.reference.pose_epoch, 7u);
  EXPECT_EQ(snapshot.reference.pitch_ref_urad, -50000);
}

TEST(V3CommandMailbox, AcceptsModularSequenceWrapFrom65535ToZero)
{
  v3_command_mailbox_t mailbox{};
  v3_command_mailbox_init(&mailbox, 9u);
  const gimbal_v3_frame_t last =
    encode_and_parse(0xFFFFu, reference_for_epoch(9u));
  const gimbal_v3_frame_t wrapped = encode_and_parse(0u, reference_for_epoch(9u));

  ASSERT_TRUE(v3_command_mailbox_publish(&mailbox, &last, 2000u));
  ASSERT_TRUE(v3_command_mailbox_publish(&mailbox, &wrapped, 2100u));

  v3_command_snapshot_t snapshot{};
  ASSERT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
  EXPECT_EQ(snapshot.sequence, 0u);
  EXPECT_EQ(snapshot.received_at_us, 2100u);
}

TEST(V3CommandMailbox, RejectsTypeFlagsAndCrcWithoutMutatingAcceptedSnapshot)
{
  v3_command_mailbox_t mailbox{};
  v3_command_mailbox_init(&mailbox, 11u);
  const gimbal_v3_frame_t accepted =
    encode_and_parse(10u, reference_for_epoch(11u));
  ASSERT_TRUE(v3_command_mailbox_publish(&mailbox, &accepted, 3000u));

  gimbal_v3_frame_t wrong_type =
    encode_and_parse(11u, reference_for_epoch(11u));
  wrong_type.message_type = GIMBAL_V3_MSG_STATE;
  EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &wrong_type, 3100u));

  gimbal_v3_frame_t invalid_flags =
    encode_and_parse(12u, reference_for_epoch(11u));
  invalid_flags.bytes[14] = 0x40u;
  invalid_flags.bytes[15] = 0u;
  write_crc(&invalid_flags);
  EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &invalid_flags, 3200u));

  gimbal_v3_frame_t bad_crc =
    encode_and_parse(13u, reference_for_epoch(11u));
  bad_crc.bytes[20] ^= 0x01u;
  EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &bad_crc, 3300u));

  v3_command_snapshot_t snapshot{};
  ASSERT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
  EXPECT_EQ(snapshot.sequence, 10u);
  EXPECT_EQ(snapshot.received_at_us, 3000u);
  EXPECT_EQ(snapshot.reference.yaw_ref_urad, 100000);
}

TEST(V3CommandMailbox, EpochChangeInvalidatesSnapshotAndStartsNewSequence)
{
  v3_command_mailbox_t mailbox{};
  v3_command_mailbox_init(&mailbox, 20u);
  const gimbal_v3_frame_t old_frame =
    encode_and_parse(500u, reference_for_epoch(20u));
  ASSERT_TRUE(v3_command_mailbox_publish(&mailbox, &old_frame, 4000u));

  v3_command_mailbox_set_epoch(&mailbox, 21u);
  v3_command_snapshot_t snapshot{};
  EXPECT_FALSE(v3_command_mailbox_snapshot(&mailbox, &snapshot));

  const gimbal_v3_frame_t new_frame =
    encode_and_parse(1u, reference_for_epoch(21u));
  ASSERT_TRUE(v3_command_mailbox_publish(&mailbox, &new_frame, 4100u));
  ASSERT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
  EXPECT_EQ(snapshot.sequence, 1u);
  EXPECT_EQ(snapshot.reference.pose_epoch, 21u);
}
