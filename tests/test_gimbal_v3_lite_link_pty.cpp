#include "io/gimbal_v3_lite_runtime_link.hpp"

#include <chrono>
#include <fcntl.h>
#include <pty.h>
#include <thread>
#include <unistd.h>

#include <gtest/gtest.h>

namespace
{
using namespace std::chrono_literals;

std::uint32_t now_us()
{
  return static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}

void write_all(int fd, std::span<const std::uint8_t> bytes)
{
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const auto count = ::write(fd, bytes.data() + offset, bytes.size() - offset);
    ASSERT_GT(count, 0);
    offset += static_cast<std::size_t>(count);
  }
}

std::optional<gimbal_v3_lite_frame_t> read_frame(int fd)
{
  gimbal_v3_lite_parser_t parser{};
  gimbal_v3_lite_parser_init(&parser);
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (std::chrono::steady_clock::now() < deadline) {
    std::uint8_t byte{};
    if (::read(fd, &byte, 1) != 1) {
      std::this_thread::sleep_for(1ms);
      continue;
    }
    gimbal_v3_lite_frame_t frame{};
    if (gimbal_v3_lite_parser_feed_byte(&parser, byte, &frame)) return frame;
  }
  return std::nullopt;
}
}

TEST(GimbalV3LiteLinkPty, SynchronizesAcceptsPoseAndStartsAfterAck)
{
  int master = -1;
  int slave = -1;
  char name[128]{};
  ASSERT_EQ(::openpty(&master, &slave, name, nullptr, nullptr), 0);
  ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
  {
    sf2::io::GimbalV3LiteLink link(name);
    for (int sample = 0; sample < 3; ++sample) {
      std::optional<gimbal_v3_lite_frame_t> request_frame;
      do {
        request_frame = read_frame(master);
        ASSERT_TRUE(request_frame.has_value());
      } while (request_frame->message_type != GIMBAL_V3_LITE_MSG_SYNC_REQUEST);
      const auto request = sf2::protocol::decode_lite_sync_request(
        std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
      ASSERT_TRUE(request.has_value());
      const sf2::protocol::LiteSyncResponse response{
        request->sync_id, request->t1_vision_us,
        request->t1_vision_us + 1000u, now_us() + 1000u};
      write_all(master, sf2::protocol::encode_lite_sync_response(response));
    }
    for (int i = 0; i < 100 && !link.clock_sync_valid(); ++i) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(link.clock_sync_valid());

    sf2::protocol::GimbalPoseState pose;
    pose.control_mode = GIMBAL_V3_LITE_MODE_TRACK;
    pose.status_flags =
      GIMBAL_V3_LITE_STATUS_IMU_VALID | GIMBAL_V3_LITE_STATUS_ZERO_READY;
    pose.pose_epoch = 7u;
    pose.ack_command_sequence = 2988u;
    pose.sample_time_ec_us = now_us() + 1000u;
    write_all(master, sf2::protocol::encode_pose(pose));
    for (int i = 0; i < 100 && !link.latest_state_sample(); ++i) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(link.latest_state_sample().has_value());

    sf2::protocol::AbsoluteAimCommand command;
    command.control_enable = true;
    command.target_valid = true;
    command.yaw_rad = 0.1;
    const auto sent = link.send_checked(command, now_us(), {}, false);
    ASSERT_TRUE(sent.sent());
    EXPECT_EQ(sent.command.sequence, 2989u);
    EXPECT_EQ(sent.command.pose_epoch, 7u);
    EXPECT_TRUE(sent.command.reference_time_valid);

    const auto stale = link.send_checked(
      command, now_us(),
      [] {
        std::this_thread::sleep_for(60ms);
        return true;
      },
      false);
    EXPECT_EQ(stale.status, sf2::io::GimbalV3LiteSendStatus::canceled);
  }
  ::close(master);
  ::close(slave);
}

TEST(GimbalV3LiteLinkPty, SeparatesDuplicateAndReorderedPoseAndDerivesMotion)
{
  int master = -1;
  int slave = -1;
  char name[128]{};
  ASSERT_EQ(::openpty(&master, &slave, name, nullptr, nullptr), 0);
  ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
  {
    sf2::io::GimbalV3LiteRuntimeLink link(name, 115200, true);
    sf2::protocol::GimbalReference unavailable_reference;
    unavailable_reference.control_enable = true;
    EXPECT_EQ(
      link.send_checked(unavailable_reference, now_us(), {}, false).status,
      sf2::io::GimbalV3SendStatus::unavailable);
    for (int sample = 0; sample < 3; ++sample) {
      std::optional<gimbal_v3_lite_frame_t> request_frame;
      do {
        request_frame = read_frame(master);
        ASSERT_TRUE(request_frame.has_value());
      } while (request_frame->message_type != GIMBAL_V3_LITE_MSG_SYNC_REQUEST);
      const auto request = sf2::protocol::decode_lite_sync_request(
        std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
      ASSERT_TRUE(request.has_value());
      write_all(
        master, sf2::protocol::encode_lite_sync_response(
          {request->sync_id, request->t1_vision_us,
            request->t1_vision_us + 1000u, now_us() + 1000u}));
    }
    for (int i = 0; i < 100 && !link.clock_sync_valid(); ++i) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(link.clock_sync_valid());

    sf2::protocol::GimbalPoseState first;
    first.status_flags =
      GIMBAL_V3_LITE_STATUS_IMU_VALID | GIMBAL_V3_LITE_STATUS_ZERO_READY;
    first.pose_epoch = 3u;
    first.sample_time_ec_us = now_us() + 1000u;
    write_all(master, sf2::protocol::encode_pose(first));
    for (int i = 0; i < 100 && !link.latest_state_sample(); ++i) {
      std::this_thread::sleep_for(1ms);
    }
    const auto first_sample = link.latest_state_sample();
    ASSERT_TRUE(first_sample.has_value());

    write_all(master, sf2::protocol::encode_pose(first));
    auto reordered = first;
    reordered.sample_time_ec_us -= 1000u;
    write_all(master, sf2::protocol::encode_pose(reordered));
    for (int i = 0; i < 100; ++i) {
      const auto counters = link.counters();
      if (counters.duplicate_state_frames == 1u &&
          counters.reordered_state_frames == 1u) {
        break;
      }
      std::this_thread::sleep_for(1ms);
    }
    EXPECT_EQ(link.counters().duplicate_state_frames, 1u);
    EXPECT_EQ(link.counters().reordered_state_frames, 1u);

    auto second = first;
    second.sample_time_ec_us += 10000u;
    constexpr double kYawRad = 0.10;
    constexpr double kPitchUpRad = 0.05;
    second.attitude =
      Eigen::AngleAxisd(kYawRad, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(kPitchUpRad, Eigen::Vector3d::UnitY());
    write_all(master, sf2::protocol::encode_pose(second));
    for (int i = 0; i < 100; ++i) {
      const auto sample = link.latest_state_sample();
      if (sample && sample->state.yaw_rad > 0.05) break;
      std::this_thread::sleep_for(1ms);
    }
    const auto sample = link.latest_state_sample();
    ASSERT_TRUE(sample.has_value());
    EXPECT_NEAR(sample->state.yaw_rad, kYawRad, 2e-4);
    EXPECT_NEAR(sample->state.pitch_down_rad, -kPitchUpRad, 2e-4);
    EXPECT_NEAR(sample->state.yaw_rate_rad_s, 10.0, 0.05);
    EXPECT_NEAR(sample->state.pitch_down_rate_rad_s, -5.0, 0.05);

    sf2::protocol::GimbalReference reference;
    reference.control_enable = true;
    reference.yaw_rad = 0.2;
    ASSERT_TRUE(link.send_checked(reference, now_us(), {}, false).sent());
    std::optional<gimbal_v3_lite_frame_t> command_frame;
    do {
      command_frame = read_frame(master);
      ASSERT_TRUE(command_frame.has_value());
    } while (command_frame->message_type != GIMBAL_V3_LITE_MSG_COMMAND);
    const auto command = sf2::protocol::decode_command(
      std::span<const std::uint8_t>(command_frame->bytes, command_frame->size));
    ASSERT_TRUE(command.has_value());
    EXPECT_NEAR(command->yaw_rad, -0.2, 1e-4);

    const auto second_sample = link.latest_state_sample();
    ASSERT_TRUE(second_sample.has_value());
    const auto pose_query_time =
      first_sample->vision_time_us +
      (second_sample->vision_time_us - first_sample->vision_time_us) / 2u;
    ASSERT_TRUE(link.pose_at(pose_query_time).has_value());

    const auto generation = link.clock_sync_generation();
    std::optional<gimbal_v3_lite_frame_t> request_frame;
    do {
      request_frame = read_frame(master);
      ASSERT_TRUE(request_frame.has_value());
    } while (request_frame->message_type != GIMBAL_V3_LITE_MSG_SYNC_REQUEST);
    const auto request = sf2::protocol::decode_lite_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    write_all(
      master, sf2::protocol::encode_lite_sync_response(
        {request->sync_id, request->t1_vision_us,
          request->t1_vision_us, request->t1_vision_us + 100000u}));
    for (int i = 0; i < 100 && link.clock_sync_generation() == generation; ++i) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_GT(link.clock_sync_generation(), generation);
    EXPECT_FALSE(link.pose_at(pose_query_time).has_value());
  }
  ::close(master);
  ::close(slave);
}
