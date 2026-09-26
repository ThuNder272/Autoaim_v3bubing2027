#include <gtest/gtest.h>

#include "app/runtime.hpp"
#include "app/v3_command_publisher.hpp"
#include "gimbal_v3_wire.h"
#include "io/gimbal_v3_link.hpp"
#include "protocol/gimbal_v3.hpp"
#include "tracking/fire_controller.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fcntl.h>
#include <fstream>
#include <future>
#include <iostream>
#include <optional>
#include <mutex>
#include <poll.h>
#include <pty.h>
#include <span>
#include <sstream>
#include <string>
#include <vector>
#include <unistd.h>

namespace
{

using sf2::app::V3RuntimePolicy;
using sf2::protocol::GimbalReference;
using sf2::protocol::GimbalState;

constexpr std::uint16_t kImuValid = 1u << 0;
constexpr std::uint16_t kTargetActive = 1u << 3;
constexpr std::uint16_t kWatchdogHold = 1u << 4;
constexpr std::uint16_t kYawSaturated = 1u << 5;

GimbalReference tracking_reference()
{
  GimbalReference reference;
  reference.pose_epoch = 7;
  reference.control_enable = true;
  reference.target_valid = true;
  reference.fire_request = true;
  reference.time_sync_valid = true;
  reference.reference_time_ec_us = 123456u;
  reference.yaw_rad = 1.25;
  reference.pitch_down_rad = -0.2;
  return reference;
}

GimbalState tracking_state()
{
  GimbalState state;
  state.pose_epoch = 7;
  state.control_mode = GIMBAL_V3_CONTROL_MODE_AUTO_TRACK;
  state.status_flags = kImuValid | kTargetActive;
  state.command_age_ms = 10;
  state.attitude_valid = true;
  state.yaw_rad = 1.24;
  state.pitch_down_rad = -0.195;
  state.yaw_rate_rad_s = 0.01;
  state.pitch_down_rate_rad_s = -0.01;
  return state;
}

std::string write_fire_config(const int stable_frames = 2)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_v3_fire_" +
                     std::to_string(
                       std::chrono::steady_clock::now().time_since_epoch().count()) +
                     ".yaml");
  std::ofstream stream(path);
  stream
    << "serial:\n"
    << "  state_timeout_ms: 50\n"
    << "fire:\n"
    << "  enabled: true\n"
    << "  stable_frames: " << stable_frames << "\n"
    << "  yaw_tolerance_deg: 1.0\n"
    << "  pitch_tolerance_deg: 1.0\n"
    << "  max_gimbal_rate_dps: 5.0\n";
  return path.string();
}

std::optional<gimbal_v3_frame_t> read_frame(int fd)
{
  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    if (::poll(&descriptor, 1, 20) <= 0) {
      continue;
    }
    std::uint8_t byte = 0;
    if (::read(fd, &byte, 1) != 1) {
      continue;
    }
    gimbal_v3_frame_t frame{};
    if (gimbal_v3_parser_feed_byte(&parser, byte, &frame)) {
      return frame;
    }
  }
  return std::nullopt;
}

std::uint32_t vision_now_us()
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

std::size_t fill_pty_output(int slave_fd)
{
  const auto flags = ::fcntl(slave_fd, F_GETFL, 0);
  if (flags < 0 || ::fcntl(slave_fd, F_SETFL, flags | O_NONBLOCK) != 0) {
    return 0;
  }
  std::array<std::uint8_t, 1024> filler{};
  std::size_t filled = 0;
  while (true) {
    const auto written = ::write(slave_fd, filler.data(), filler.size());
    if (written > 0) {
      filled += static_cast<std::size_t>(written);
      continue;
    }
    if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      std::uint8_t byte = 0;
      while (true) {
        const auto final_write = ::write(slave_fd, &byte, 1);
        if (final_write == 1) {
          ++filled;
          continue;
        }
        if (final_write < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
          return filled;
        }
        return 0;
      }
    }
    return 0;
  }
}

std::size_t count_reference_frames(int fd, std::chrono::milliseconds idle_timeout)
{
  gimbal_v3_parser_t parser{};
  gimbal_v3_parser_init(&parser);
  std::size_t count = 0;
  auto deadline = std::chrono::steady_clock::now() + idle_timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    if (::poll(&descriptor, 1, 10) <= 0) {
      continue;
    }
    std::uint8_t byte = 0;
    if (::read(fd, &byte, 1) != 1) {
      continue;
    }
    deadline = std::chrono::steady_clock::now() + idle_timeout;
    gimbal_v3_frame_t frame{};
    if (gimbal_v3_parser_feed_byte(&parser, byte, &frame) &&
        frame.message_type == GIMBAL_V3_MSG_REFERENCE)
    {
      ++count;
    }
  }
  return count;
}

class V3RuntimeTimingTest : public ::testing::Test
{
protected:
  int master = -1, slave = -1;
  std::unique_ptr<sf2::io::GimbalV3Link> link;
  void SetUp() override {
    char name[128]{};
    ASSERT_EQ(openpty(&master, &slave, name, nullptr, nullptr), 0);
    link = std::make_unique<sf2::io::GimbalV3Link>(name);
    exchange(1000);
    ASSERT_TRUE(link->clock_sync_valid());
  }
  void TearDown() override {
    link.reset();
    if (master >= 0) close(master);
    if (slave >= 0) close(slave);
  }
  void exchange(std::uint32_t offset, bool slow = false) {
    auto f = read_frame(master);
    ASSERT_TRUE(f);
    while (f && f->message_type != GIMBAL_V3_MSG_SYNC_REQUEST) f = read_frame(master);
    ASSERT_TRUE(f);
    auto request = sf2::protocol::decode_sync_request({f->bytes, f->size});
    ASSERT_TRUE(request);
    const auto t2 = request->t1_vision_us + offset;
    const auto t3 = slow ? t2 : vision_now_us() + offset;
    if (slow) std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const auto count = link->counters().sync_responses;
    write_all(master, sf2::protocol::encode_sync_response(
      {request->sync_id, request->t1_vision_us, t2, t3}, 1, t3));
    for (int i = 0; i < 100 && link->counters().sync_responses == count; ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_GT(link->counters().sync_responses, count);
  }
  void state(std::uint16_t seq, std::uint32_t time, double yaw) {
    auto s = tracking_state();
    s.status_flags |= 1u << 1;
    s.yaw_rad = yaw;
    s.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    write_all(master, sf2::protocol::encode_state(s, seq, time));
  }
};

TEST_F(V3RuntimeTimingTest, ReceiptTimestampWaitsForDelayed100HzBracketAndTimesOutClosed)
{
  const V3RuntimePolicy policy(false, 50);
  const auto frame_time = vision_now_us();
  const auto ec_time = *link->ec_time_for(frame_time);
  state(1, ec_time - 5000, 0.1);
  for (int i = 0; i < 100 && link->counters().state_frames < 1; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_FALSE(link->pose_at(frame_time));
  // A 100 Hz sample after receipt takes another 5 ms plus about 5.2 ms
  // UART serialization. Fast inference can finish before this frame arrives.
  auto incoming = std::async(std::launch::async, [&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(11));
    state(2, ec_time + 5000, 0.3);
  });
  const auto pose = policy.frame_pose(*link, frame_time);
  incoming.get();
  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->yaw_rad, 0.2, 1e-5);
  EXPECT_TRUE(policy.pose_usable(pose, link->latest_state(), true, link->clock_sync_valid()));
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(policy.frame_pose(*link, frame_time + 50000));
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(100));
}

TEST_F(V3RuntimeTimingTest, ClockAnomaliesDiscardMappedHistoryAndPublisherDerivatives)
{
  const auto fire_path = write_fire_config();
  sf2::tracking::FireController fire(fire_path);
  sf2::app::V3CommandPublisher publisher(*link, fire, true, std::chrono::milliseconds(10), false);
  std::uint16_t sequence = 0;
  std::uint32_t offset = 1000;
  for (const bool high_rtt : {false, true}) {
    const auto query = vision_now_us();
    const auto ec = *link->ec_time_for(query);
    state(++sequence, ec - 5000, 0.1);
    state(++sequence, ec + 5000, 0.3);
    for (int i = 0; i < 100 && !link->pose_at(query); ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_TRUE(link->pose_at(query));
    auto reference = tracking_reference();
    reference.velocity_valid = reference.acceleration_valid = true;
    reference.yaw_rate_rad_s = 1.0;
    reference.yaw_acceleration_rad_s2 = 2.0;
    publisher.update({reference, query, 3});
    if (!high_rtt) offset += 10000;
    exchange(offset, high_rtt);
    EXPECT_FALSE(link->clock_sync_valid());
    EXPECT_FALSE(link->pose_at(query));
    EXPECT_FALSE(link->latest_state_sample());
    const auto result = publisher.publish_once();
    ASSERT_TRUE(result.reference_sent);
    ASSERT_TRUE(result.sent_reference);
    EXPECT_FALSE(result.sent_reference->time_sync_valid);
    EXPECT_FALSE(result.sent_reference->fire_request);
    EXPECT_FALSE(result.sent_reference->velocity_valid);
    EXPECT_FALSE(result.sent_reference->acceleration_valid);
    // Reacquisition must not resurrect states mapped under the old offset.
    const int remaining = high_rtt ? 3 : 2;
    for (int i = 0; i < remaining; ++i) exchange(offset);
    ASSERT_TRUE(link->clock_sync_valid());
    EXPECT_FALSE(link->pose_at(query));
  }
  std::filesystem::remove(fire_path);
}

TEST_F(V3RuntimeTimingTest, ClockReacquisitionCannotReuseAnOldPublisherSnapshot)
{
  const auto path = write_fire_config();
  sf2::tracking::FireController fire(path);
  sf2::app::V3CommandPublisher publisher(*link, fire, true, std::chrono::milliseconds(10),
    false, std::chrono::milliseconds(50), std::chrono::seconds(5));
  auto reference = tracking_reference();
  reference.velocity_valid = reference.acceleration_valid = true;
  sf2::app::V3CommandSnapshot computed{reference, vision_now_us(), 3};
  computed.clock_generation = link->clock_sync_generation();
  publisher.update(computed);
  exchange(11000);
  exchange(11000);
  exchange(11000);
  ASSERT_TRUE(link->clock_sync_valid());
  const auto record = publisher.publish_once();
  ASSERT_TRUE(record.sent_reference);
  EXPECT_FALSE(record.sent_reference->target_valid);
  EXPECT_FALSE(record.sent_reference->fire_request);
  EXPECT_FALSE(record.sent_reference->velocity_valid);
  EXPECT_FALSE(record.sent_reference->acceleration_valid);
  // Inference may finish after reacquisition. Submitting its old pose mapping
  // must not relabel that result as a newly computed, safe command.
  publisher.update(computed);
  std::this_thread::sleep_for(std::chrono::milliseconds(11));
  const auto late = publisher.publish_once();
  ASSERT_TRUE(late.sent_reference);
  EXPECT_FALSE(late.sent_reference->target_valid);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, ShadowClearsOnlyControlAndFire)
{
  V3RuntimePolicy policy(false, 50);
  const auto input = tracking_reference();

  EXPECT_FALSE(policy.control_enable(true));
  const auto output = policy.apply_output_policy(input, true);

  EXPECT_FALSE(output.control_enable);
  EXPECT_FALSE(output.fire_request);
  EXPECT_TRUE(output.target_valid);
  EXPECT_TRUE(output.time_sync_valid);
  EXPECT_EQ(output.pose_epoch, input.pose_epoch);
  EXPECT_EQ(output.reference_time_ec_us, input.reference_time_ec_us);
  EXPECT_DOUBLE_EQ(output.yaw_rad, input.yaw_rad);
  EXPECT_DOUBLE_EQ(output.pitch_down_rad, input.pitch_down_rad);
}

TEST(V3RuntimePolicy, PublishesSelectedTrajectoryEpochButUsesFrameTimeForHold)
{
  sf2::tracking::TrackResult result;
  result.absolute_reference = tracking_reference();
  result.absolute_reference_vision_time_us = 205000u;
  EXPECT_EQ(V3RuntimePolicy::reference_vision_time_us(result, 200000u), 205000u);
  result.absolute_reference.reset();
  EXPECT_EQ(V3RuntimePolicy::reference_vision_time_us(result, 200000u), 200000u);
  result.absolute_reference = tracking_reference();
  result.absolute_reference_vision_time_us = 0u;
  EXPECT_EQ(V3RuntimePolicy::reference_vision_time_us(result, 200000u), 0u);
}

TEST(V3RuntimePolicy, FireSafetyRejectsEpochAgeSyncModeAndFaultFlags)
{
  V3RuntimePolicy policy(true, 50);
  const auto reference = tracking_reference();
  auto state = tracking_state();

  EXPECT_TRUE(policy.fire_allowed(state, reference, true, true));

  state.pose_epoch = 8;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
  state.pose_epoch = 7;
  state.command_age_ms = 60;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
  state.command_age_ms = 10;
  EXPECT_FALSE(policy.fire_allowed(state, reference, false, true));
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, false));
  state.control_mode = GIMBAL_V3_CONTROL_MODE_AUTO_HOLD;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
  state.control_mode = GIMBAL_V3_CONTROL_MODE_AUTO_TRACK;
  state.status_flags |= kWatchdogHold;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
  state.status_flags = kImuValid | kTargetActive | kYawSaturated;
  EXPECT_FALSE(policy.fire_allowed(state, reference, true, true));
}

TEST(V3RuntimePolicy, LostTargetHoldsLatestStateInsteadOfHistoricalSolverPose)
{
  sf2::io::GimbalV3Pose pose;
  pose.pose_epoch = 12;
  pose.yaw_rad = -2.2;
  pose.pitch_down_rad = 0.31;
  auto state = tracking_state();
  state.pose_epoch = pose.pose_epoch;
  state.yaw_rad = 1.1;
  state.pitch_down_rad = -0.24;

  const auto hold = V3RuntimePolicy(true, 50).make_state_hold(state);

  EXPECT_EQ(hold.pose_epoch, 12u);
  EXPECT_TRUE(hold.control_enable);
  EXPECT_FALSE(hold.target_valid);
  EXPECT_FALSE(hold.fire_request);
  EXPECT_DOUBLE_EQ(hold.yaw_rad, state.yaw_rad);
  EXPECT_DOUBLE_EQ(hold.pitch_down_rad, state.pitch_down_rad);
  EXPECT_NE(hold.yaw_rad, pose.yaw_rad);
  EXPECT_NE(hold.pitch_down_rad, pose.pitch_down_rad);
}

TEST(V3RuntimePolicy, PoseUseRequiresFreshSynchronizedMatchingQuaternionState)
{
  V3RuntimePolicy policy(true, 50);
  sf2::io::GimbalV3Pose pose;
  pose.pose_epoch = 7;
  auto state = tracking_state();

  EXPECT_TRUE(policy.pose_usable(pose, state, true, true));
  state.pose_epoch = 8;
  EXPECT_FALSE(policy.pose_usable(pose, state, true, true));
  state.pose_epoch = 7;
  state.attitude_valid = false;
  EXPECT_FALSE(policy.pose_usable(pose, state, true, true));
  state.attitude_valid = true;
  EXPECT_FALSE(policy.pose_usable(pose, state, false, true));
  EXPECT_FALSE(policy.pose_usable(pose, state, true, false));
  EXPECT_FALSE(policy.pose_usable(std::nullopt, state, true, true));
}

TEST(V3RuntimePolicy, MissingFramePoseUsesLatestQuaternionStateForSafeHold)
{
  auto state = tracking_state();
  state.yaw_rad = 0.0;
  state.pitch_down_rad = 0.27;

  const auto hold = V3RuntimePolicy(true, 50).make_state_hold(state);

  EXPECT_EQ(hold.pose_epoch, state.pose_epoch);
  EXPECT_TRUE(hold.control_enable);
  EXPECT_FALSE(hold.target_valid);
  EXPECT_FALSE(hold.fire_request);
  EXPECT_DOUBLE_EQ(hold.yaw_rad, 0.0);
  EXPECT_DOUBLE_EQ(hold.pitch_down_rad, 0.27);
}

TEST(V3RuntimePolicy, V3FireControllerUsesAbsoluteStateErrorAndStableFrames)
{
  const auto path = write_fire_config();
  sf2::tracking::FireController controller(path);
  const auto reference = tracking_reference();
  auto state = tracking_state();
  const auto now = std::chrono::steady_clock::now();
  sf2::tracking::V3FireInput input;
  input.reference = reference;
  input.state = state;
  input.state_sequence = 10;
  input.state_received_at = now;
  input.clock_sync_valid = true;
  input.reference_sent = true;
  input.target_id = 3;
  input.command_sequence = 50;
  input.state->last_command_sequence = 50;
  input.state->echo_reference_time_ec_us = input.reference->reference_time_ec_us;

  auto first = controller.decide_v3(input, now);
  EXPECT_FALSE(first.fire);
  EXPECT_EQ(first.block_reason, "stable_frames");
  EXPECT_EQ(first.stable_count, 1);

  const auto duplicate = controller.decide_v3(input, now);
  EXPECT_FALSE(duplicate.fire);
  EXPECT_EQ(duplicate.block_reason, "duplicate_state");
  EXPECT_EQ(duplicate.stable_count, 1);

  input.state_sequence = 11;
  const auto repeated_command = controller.decide_v3(input, now);
  EXPECT_FALSE(repeated_command.fire);
  EXPECT_EQ(repeated_command.block_reason, "duplicate_command_ack");
  EXPECT_EQ(repeated_command.stable_count, 1);

  input.command_sequence = 51;
  input.reference->reference_time_ec_us += 10u;
  input.state->last_command_sequence = 51;
  input.state->echo_reference_time_ec_us = input.reference->reference_time_ec_us;
  input.state_sequence = 12;
  const auto second = controller.decide_v3(input, now);
  EXPECT_TRUE(second.fire);
  EXPECT_EQ(second.block_reason, "ready");
  EXPECT_EQ(second.stable_count, 2);

  auto switched = input;
  switched.target_id = 4;
  switched.state_sequence = 12;
  EXPECT_FALSE(controller.v3_fire_safe(switched, now));

  input.state->yaw_rad = reference.yaw_rad - 0.1;
  input.state_sequence = 13;
  const auto off_target = controller.decide_v3(input, now);
  EXPECT_FALSE(off_target.fire);
  EXPECT_EQ(off_target.block_reason, "position_error");
  EXPECT_NEAR(off_target.yaw_error_rad, 0.1, 1e-12);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, V3FireStabilityResetsOnEveryInvalidEvidencePath)
{
  const auto path = write_fire_config();
  const auto now = std::chrono::steady_clock::now();
  const auto make_input = [&](std::uint16_t sequence) {
    sf2::tracking::V3FireInput input;
    input.reference = tracking_reference();
    input.state = tracking_state();
    input.state_sequence = sequence;
    input.state_received_at = now;
    input.clock_sync_valid = true;
    input.reference_sent = true;
    input.target_id = 3;
    input.command_sequence = sequence;
    input.state->last_command_sequence = sequence;
    input.state->echo_reference_time_ec_us = input.reference->reference_time_ec_us;
    return input;
  };

  const auto expect_reset = [&](auto mutate, const std::string & reason) {
    sf2::tracking::FireController controller(path);
    auto valid = make_input(20);
    EXPECT_EQ(controller.decide_v3(valid, now).stable_count, 1);
    auto invalid = make_input(21);
    mutate(invalid);
    const auto decision = controller.decide_v3(invalid, now);
    EXPECT_FALSE(decision.fire);
    EXPECT_EQ(decision.stable_count, 0);
    EXPECT_EQ(decision.block_reason, reason);
  };

  expect_reset(
    [&](auto & input) { input.state_received_at = now - std::chrono::milliseconds(51); },
    "state_stale");
  expect_reset(
    [](auto & input) { input.state.reset(); input.state_sequence.reset(); },
    "state_missing");
  expect_reset([](auto & input) { input.clock_sync_valid = false; }, "time_unsynchronized");
  expect_reset(
    [](auto & input) { input.reference->pose_epoch++; }, "pose_epoch_mismatch");
  expect_reset(
    [](auto & input) {
      input.reference->pose_epoch++;
      input.state->pose_epoch++;
    },
    "pose_epoch_changed");
  expect_reset([](auto & input) { input.reference->target_valid = false; }, "no_target");
  expect_reset([](auto & input) { input.target_id = 4; }, "target_switch");
  expect_reset([](auto & input) { input.reference_sent = false; }, "reference_unsent");
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, FireEvidenceRequiresExactSuccessfulCommandAcknowledgement)
{
  const auto path = write_fire_config();
  sf2::tracking::FireController controller(path);
  const auto now = std::chrono::steady_clock::now();
  sf2::tracking::V3FireInput input;
  input.reference = tracking_reference();
  input.state = tracking_state();
  input.state_sequence = 30;
  input.state_received_at = now;
  input.clock_sync_valid = true;
  input.reference_sent = true;
  input.target_id = 3;
  input.command_sequence = 71;

  input.state->last_command_sequence = 70;
  input.state->echo_reference_time_ec_us = input.reference->reference_time_ec_us;
  auto old_sequence = controller.decide_v3(input, now);
  EXPECT_EQ(old_sequence.block_reason, "command_unacknowledged");
  EXPECT_EQ(old_sequence.stable_count, 0);

  input.state_sequence = 31;
  input.state->last_command_sequence = 71;
  input.state->echo_reference_time_ec_us = input.reference->reference_time_ec_us - 1u;
  auto wrong_time = controller.decide_v3(input, now);
  EXPECT_EQ(wrong_time.block_reason, "command_unacknowledged");
  EXPECT_EQ(wrong_time.stable_count, 0);

  input.state_sequence = 32;
  input.state->echo_reference_time_ec_us = input.reference->reference_time_ec_us;
  auto exact = controller.decide_v3(input, now);
  EXPECT_EQ(exact.block_reason, "stable_frames");
  EXPECT_EQ(exact.stable_count, 1);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, PtyShadowFrameKeepsNonzeroAbsoluteTarget)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto shadow =
      V3RuntimePolicy(false, 50).apply_output_policy(tracking_reference(), true);
    ASSERT_TRUE(link.send(shadow, 123000u));
    const auto frame = read_frame(master_fd);
    ASSERT_TRUE(frame.has_value());
    ASSERT_EQ(frame->message_type, GIMBAL_V3_MSG_REFERENCE);
    const auto decoded = sf2::protocol::decode_reference(
      std::span<const std::uint8_t>(frame->bytes, frame->size));
    ASSERT_TRUE(decoded.has_value());
    EXPECT_FALSE(decoded->control_enable);
    EXPECT_FALSE(decoded->fire_request);
    EXPECT_TRUE(decoded->target_valid);
    EXPECT_NE(decoded->yaw_rad, 0.0);
    EXPECT_NE(decoded->pitch_down_rad, 0.0);
    std::cout << "PTY_SHADOW CONTROL_ENABLE=" << decoded->control_enable
              << " FIRE_REQUEST=" << decoded->fire_request
              << " TARGET_VALID=" << decoded->target_valid
              << " YAW_RAD=" << decoded->yaw_rad
              << " PITCH_RAD=" << decoded->pitch_down_rad << '\n';
  }
  ::close(master_fd);
  ::close(slave_fd);
}

TEST(V3RuntimePolicy, PtyLinkExposesClockMappingForRuntimeAndTrace)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    ASSERT_EQ(request_frame->message_type, GIMBAL_V3_MSG_SYNC_REQUEST);
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    const auto bytes =
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us);
    write_all(master_fd, bytes);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());
    EXPECT_NEAR(link.clock_offset_us(), 1000.0, 1000.0);
    EXPECT_GE(link.clock_rtt_us(), 0.0);
    const auto mapped = link.ec_time_for(123000u);
    ASSERT_TRUE(mapped.has_value());
    EXPECT_NE(*mapped, 123000u);

    auto state = tracking_state();
    const auto state_bytes =
      sf2::protocol::encode_state(state, 42, vision_now_us() + 1000u);
    write_all(master_fd, state_bytes);
    const auto state_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.latest_state_sample().has_value() &&
           std::chrono::steady_clock::now() < state_deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto sample = link.latest_state_sample();
    ASSERT_TRUE(sample.has_value());
    EXPECT_EQ(sample->sequence, 42u);
    EXPECT_EQ(sample->state.pose_epoch, state.pose_epoch);
    EXPECT_LT(
      std::chrono::steady_clock::now() - sample->received_at,
      std::chrono::milliseconds(50));
  }
  ::close(master_fd);
  ::close(slave_fd);
}

TEST(V3RuntimePolicy, PublisherMaintainsHundredHertzWithSlowReferenceUpdates)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    publisher.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(205));
    publisher.stop();

    const auto reference_count =
      count_reference_frames(master_fd, std::chrono::milliseconds(40));
    EXPECT_GE(reference_count, 19u);
    EXPECT_LE(reference_count, 22u);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, PublisherCountsOnlyAcknowledgedSentCommand)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto sync_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());

    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    const auto first = publisher.publish_once();
    ASSERT_TRUE(first.reference_sent);
    ASSERT_TRUE(first.sent_reference.has_value());

    auto state = tracking_state();
    state.last_command_sequence = static_cast<std::uint16_t>(first.command_sequence - 1u);
    state.echo_reference_time_ec_us = first.sent_reference->reference_time_ec_us;
    write_all(
      master_fd,
      sf2::protocol::encode_state(state, 40, vision_now_us() + 1000u));
    const auto old_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while ((!link.latest_state_sample() || link.latest_state_sample()->sequence != 40u) &&
           std::chrono::steady_clock::now() < old_deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const auto old_ack = publisher.publish_once();
    EXPECT_EQ(old_ack.fire_decision.block_reason, "command_unacknowledged");
    EXPECT_EQ(old_ack.fire_decision.stable_count, 0);

    state.last_command_sequence = first.command_sequence;
    state.echo_reference_time_ec_us = first.sent_reference->reference_time_ec_us;
    write_all(
      master_fd,
      sf2::protocol::encode_state(state, 41, vision_now_us() + 1000u));
    const auto exact_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while ((!link.latest_state_sample() || link.latest_state_sample()->sequence != 41u) &&
           std::chrono::steady_clock::now() < exact_deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const auto exact_ack = publisher.publish_once();
    EXPECT_EQ(exact_ack.fire_decision.block_reason, "stable_frames");
    EXPECT_EQ(exact_ack.fire_decision.stable_count, 1);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, ChangedSetpointCannotInheritAcknowledgedFireReadiness)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto sync_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());

    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false);
    auto reference_a = tracking_reference();
    publisher.update({reference_a, vision_now_us(), 3});
    auto command = publisher.publish_once();
    ASSERT_TRUE(command.reference_sent);

    std::uint16_t state_frame_sequence = 60;
    const auto acknowledge_then_publish =
      [&](const sf2::app::V3PublishRecord & acknowledged, const double actual_yaw) {
        EXPECT_TRUE(acknowledged.sent_reference.has_value());
        if (!acknowledged.sent_reference) {
          return sf2::app::V3PublishRecord{};
        }
        auto state = tracking_state();
        state.yaw_rad = actual_yaw;
        state.pitch_down_rad = acknowledged.sent_reference->pitch_down_rad;
        state.last_command_sequence = acknowledged.command_sequence;
        state.echo_reference_time_ec_us =
          acknowledged.sent_reference->reference_time_ec_us;
        const auto frame_sequence = state_frame_sequence++;
        write_all(
          master_fd,
          sf2::protocol::encode_state(
            state, frame_sequence, vision_now_us() + 1000u));
        const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while ((!link.latest_state_sample() ||
                link.latest_state_sample()->sequence != frame_sequence) &&
               std::chrono::steady_clock::now() < deadline)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        return publisher.publish_once();
      };

    command = acknowledge_then_publish(command, reference_a.yaw_rad);
    EXPECT_EQ(command.fire_decision.stable_count, 1);
    command = acknowledge_then_publish(command, reference_a.yaw_rad);
    EXPECT_EQ(command.fire_decision.stable_count, 2);
    command = acknowledge_then_publish(command, reference_a.yaw_rad);
    ASSERT_TRUE(command.sent_reference.has_value());
    EXPECT_TRUE(command.sent_reference->fire_request);

    auto reference_b = reference_a;
    reference_b.yaw_rad += 0.2;
    publisher.update({reference_b, vision_now_us(), 3});
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    auto changed = publisher.publish_once();
    ASSERT_TRUE(changed.sent_reference.has_value());
    EXPECT_FALSE(changed.sent_reference->fire_request);
    EXPECT_EQ(changed.fire_decision.stable_count, 0);

    changed = acknowledge_then_publish(changed, reference_b.yaw_rad);
    EXPECT_FALSE(changed.sent_reference->fire_request);
    changed = acknowledge_then_publish(changed, reference_b.yaw_rad);
    EXPECT_FALSE(changed.sent_reference->fire_request);
    changed = acknowledge_then_publish(changed, reference_b.yaw_rad);
    ASSERT_TRUE(changed.sent_reference.has_value());
    EXPECT_TRUE(changed.sent_reference->fire_request);

    publisher.clear();
    publisher.update({reference_b, vision_now_us(), 3});
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const auto after_clear = publisher.publish_once();
    ASSERT_TRUE(after_clear.sent_reference.has_value());
    EXPECT_FALSE(after_clear.sent_reference->fire_request);
    EXPECT_EQ(after_clear.fire_decision.stable_count, 0);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, UnchangedWireSetpointReachesFireUnder210FpsRefreshes)
{
  const auto path = write_fire_config(3);
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto sync_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());

    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false);
    const auto reference = tracking_reference();
    publisher.update({reference, vision_now_us(), 3});
    auto command = publisher.publish_once();
    ASSERT_TRUE(command.reference_sent);

    std::uint16_t state_frame_sequence = 100;
    const auto acknowledge_after_camera_refreshes =
      [&](const sf2::app::V3PublishRecord & acknowledged) {
        EXPECT_TRUE(acknowledged.sent_reference.has_value());
        if (!acknowledged.sent_reference) {
          return sf2::app::V3PublishRecord{};
        }
        auto state = tracking_state();
        state.yaw_rad = acknowledged.sent_reference->yaw_rad;
        state.pitch_down_rad = acknowledged.sent_reference->pitch_down_rad;
        state.last_command_sequence = acknowledged.command_sequence;
        state.echo_reference_time_ec_us =
          acknowledged.sent_reference->reference_time_ec_us;
        const auto frame_sequence = state_frame_sequence++;
        write_all(
          master_fd,
          sf2::protocol::encode_state(
            state, frame_sequence, vision_now_us() + 1000u));
        const auto state_deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while ((!link.latest_state_sample() ||
                link.latest_state_sample()->sequence != frame_sequence) &&
               std::chrono::steady_clock::now() < state_deadline)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        for (int refresh = 0; refresh < 3; ++refresh) {
          std::this_thread::sleep_for(std::chrono::microseconds(4762));
          publisher.update({reference, vision_now_us(), 3});
        }
        return publisher.publish_once();
      };

    for (int interval = 0; interval < 4; ++interval) {
      command = acknowledge_after_camera_refreshes(command);
      ASSERT_TRUE(command.reference_sent);
    }
    ASSERT_TRUE(command.sent_reference.has_value());
    EXPECT_EQ(command.fire_decision.stable_count, 3);
    EXPECT_TRUE(command.sent_reference->fire_request);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, OneWireUnitYawAndPitchChangesResetFireReadiness)
{
  const auto path = write_fire_config(3);
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto sync_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());

    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false);
    auto reference = tracking_reference();
    publisher.update({reference, vision_now_us(), 3});
    auto command = publisher.publish_once();
    ASSERT_TRUE(command.reference_sent);

    std::uint16_t state_frame_sequence = 120;
    const auto acknowledge_after_camera_refreshes =
      [&](const sf2::app::V3PublishRecord & acknowledged) {
        EXPECT_TRUE(acknowledged.sent_reference.has_value());
        if (!acknowledged.sent_reference) {
          return sf2::app::V3PublishRecord{};
        }
        auto state = tracking_state();
        state.yaw_rad = acknowledged.sent_reference->yaw_rad;
        state.pitch_down_rad = acknowledged.sent_reference->pitch_down_rad;
        state.last_command_sequence = acknowledged.command_sequence;
        state.echo_reference_time_ec_us =
          acknowledged.sent_reference->reference_time_ec_us;
        const auto frame_sequence = state_frame_sequence++;
        write_all(
          master_fd,
          sf2::protocol::encode_state(
            state, frame_sequence, vision_now_us() + 1000u));
        const auto state_deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(1);
        while ((!link.latest_state_sample() ||
                link.latest_state_sample()->sequence != frame_sequence) &&
               std::chrono::steady_clock::now() < state_deadline)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        for (int refresh = 0; refresh < 3; ++refresh) {
          std::this_thread::sleep_for(std::chrono::microseconds(4762));
          publisher.update({reference, vision_now_us(), 3});
        }
        return publisher.publish_once();
      };

    for (int axis = 0; axis < 2; ++axis) {
      for (int interval = 0; interval < 4; ++interval) {
        command = acknowledge_after_camera_refreshes(command);
        ASSERT_TRUE(command.reference_sent);
      }
      ASSERT_TRUE(command.sent_reference.has_value());
      ASSERT_TRUE(command.sent_reference->fire_request);

      if (axis == 0) {
        reference.yaw_rad += 0.000001;
      } else {
        reference.pitch_down_rad += 0.000001;
      }
      publisher.update({reference, vision_now_us(), 3});
      std::this_thread::sleep_for(std::chrono::milliseconds(11));
      command = publisher.publish_once();
      ASSERT_TRUE(command.sent_reference.has_value());
      EXPECT_FALSE(command.sent_reference->fire_request);
      EXPECT_EQ(command.fire_decision.stable_count, 0);
    }
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, ExpiredSnapshotPublishesFailSafeReference)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false,
      std::chrono::milliseconds(50), std::chrono::milliseconds(20));
    publisher.update({tracking_reference(), vision_now_us(), 3});
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const auto record = publisher.publish_once();
    ASSERT_TRUE(record.reference_sent);
    ASSERT_TRUE(record.sent_reference.has_value());
    EXPECT_FALSE(record.sent_reference->target_valid);
    EXPECT_FALSE(record.sent_reference->fire_request);
    EXPECT_FALSE(record.sent_reference->control_enable);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, NearExpirySnapshotReservesWireCompletionMargin)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false,
      std::chrono::milliseconds(50), std::chrono::milliseconds(30));
    publisher.update({tracking_reference(), vision_now_us(), 3});
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto record = publisher.publish_once();
    ASSERT_TRUE(record.reference_sent);
    ASSERT_TRUE(record.sent_reference.has_value());
    EXPECT_FALSE(record.sent_reference->target_valid);
    EXPECT_FALSE(record.sent_reference->control_enable);
    EXPECT_FALSE(record.sent_reference->fire_request);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, ClearSerializesWithInFlightPublishAndResetsNextGeneration)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    std::mutex hook_mutex;
    std::condition_variable hook_condition;
    bool entered_hook = false;
    bool release_hook = false;
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false,
      std::chrono::milliseconds(50), std::chrono::milliseconds(100),
      [&] {
        std::unique_lock<std::mutex> lock(hook_mutex);
        entered_hook = true;
        hook_condition.notify_all();
        hook_condition.wait(lock, [&] { return release_hook; });
      });
    publisher.update({tracking_reference(), vision_now_us(), 3});

    std::optional<sf2::app::V3PublishRecord> record;
    std::thread publishing([&] { record = publisher.publish_once(); });
    {
      std::unique_lock<std::mutex> lock(hook_mutex);
      ASSERT_TRUE(hook_condition.wait_for(
        lock, std::chrono::seconds(1), [&] { return entered_hook; }));
    }
    auto clearing = std::async(std::launch::async, [&] { publisher.clear(); });
    EXPECT_EQ(
      clearing.wait_for(std::chrono::milliseconds(1)),
      std::future_status::timeout);
    {
      std::lock_guard<std::mutex> lock(hook_mutex);
      release_hook = true;
    }
    hook_condition.notify_all();
    publishing.join();
    ASSERT_EQ(clearing.wait_for(std::chrono::seconds(1)), std::future_status::ready);
    clearing.get();

    ASSERT_TRUE(record.has_value());
    EXPECT_TRUE(record->reference_sent);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const auto next_generation = publisher.publish_once();
    ASSERT_TRUE(next_generation.sent_reference.has_value());
    EXPECT_FALSE(next_generation.sent_reference->fire_request);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, TransactionRecordsAreConsumedExactlyOnce)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false);
    auto_aim::AimPoint point;
    point.valid = true;
    point.xyza = Eigen::Vector4d(3, 4, .25, 0);
    point.pitch_drop_rad = .04;
    publisher.update({tracking_reference(), vision_now_us(), 3, point});
    publisher.publish_once();
    point.xyza.z() = 2.0;
    publisher.update({tracking_reference(), vision_now_us(), 3, point});
    publisher.publish_once();

    const auto records = publisher.drain_records();
    ASSERT_EQ(records.size(), 2u);
    EXPECT_LT(records[0].transaction_sequence, records[1].transaction_sequence);
    EXPECT_TRUE(records[0].reference_sent);
    ASSERT_TRUE(records[0].sent_aim_point.has_value());
    EXPECT_DOUBLE_EQ(records[0].sent_aim_point->xyza.z(), .25);
    sf2::app::DebugFrameState debug;
    sf2::app::populate_v3_debug(debug, records[0]);
    sf2::tracking::TrackResult newer_frame;
    newer_frame.aim_pitch_drop_rad = 2.0;
    const auto trace = sf2::app::FrameTrace::build(
      cv::Size{}, std::chrono::steady_clock::now(), {}, {}, newer_frame, debug);
    EXPECT_TRUE(trace.v3_pitch_evidence_valid);
    EXPECT_DOUBLE_EQ(trace.v3_aim_world_z_m, .25);
    EXPECT_DOUBLE_EQ(trace.v3_aim_ballistic_pitch_down_rad, -.04);
    EXPECT_FALSE(records[1].reference_sent);
    EXPECT_FALSE(records[1].sent_aim_point.has_value());
    EXPECT_EQ(records[1].send_status, sf2::io::GimbalV3SendStatus::rate_limited);
    EXPECT_TRUE(publisher.drain_records().empty());
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, TransactionQueueIsBoundedAndReportsDroppedEvents)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false,
      std::chrono::milliseconds(50), std::chrono::milliseconds(100), {}, 3);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    for (int index = 0; index < 5; ++index) {
      publisher.publish_once();
    }

    const auto records = publisher.drain_records();
    ASSERT_EQ(records.size(), 3u);
    EXPECT_EQ(publisher.dropped_record_count(), 2u);
    EXPECT_EQ(records.back().dropped_events_total, 2u);
    EXPECT_EQ(records.front().transaction_sequence, 3u);
    EXPECT_TRUE(publisher.drain_records().empty());
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, StopDrainsTailRecordsExactlyOnce)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    publisher.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    const auto tail = publisher.stop_and_drain_records();
    EXPECT_GE(tail.size(), 3u);
    EXPECT_TRUE(publisher.drain_records().empty());
    EXPECT_TRUE(publisher.stop_and_drain_records().empty());
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, FrozenReaderFinalAuditRecordsLateStateWithoutTransmitting)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(master_fd, sf2::protocol::encode_sync_response(response, 1, response.t3_ec_send_us));
    ASSERT_TRUE(link.clock_sync_valid() || [&] {
      for (int index = 0; index < 100 && !link.clock_sync_valid(); ++index) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      return link.clock_sync_valid();
    }());

    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false);
    auto state = tracking_state();
    const auto base_ec = vision_now_us() + 1000u;
    write_all(master_fd, sf2::protocol::encode_state(state, 10, base_ec));
    for (int index = 0; index < 100 && link.counters().state_frames < 1; ++index) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(link.counters().state_frames, 1u);
    publisher.publish_once();
    state.yaw_rad = 1.3;
    write_all(master_fd, sf2::protocol::encode_state(state, 11, base_ec + 10000u));
    for (int index = 0; index < 100 && link.counters().state_frames < 2; ++index) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(link.counters().state_frames, 2u);
    auto rejected = state;
    rejected.status_flags = 1u << 7;  // rejected duplicate carrying FIRE_OUTPUT
    write_all(master_fd, sf2::protocol::encode_state(rejected, 11, base_ec + 11000u));
    rejected.status_flags = 1u << 8;  // rejected reorder carrying epoch mismatch
    write_all(master_fd, sf2::protocol::encode_state(rejected, 10, base_ec + 12000u));
    rejected.attitude_valid = false;
    write_all(master_fd, sf2::protocol::encode_state(rejected, 12, base_ec + 13000u));
    for (int index = 0; index < 100; ++index) {
      const auto counters = link.counters();
      if (counters.duplicate_state_frames == 1 && counters.reordered_state_frames == 1 &&
          counters.decode_invalid_state_frames == 1) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(link.counters().duplicate_state_frames, 1u);
    ASSERT_EQ(link.counters().reordered_state_frames, 1u);
    ASSERT_EQ(link.counters().decode_invalid_state_frames, 1u);
    const auto sync_expiry = std::chrono::steady_clock::now() + std::chrono::milliseconds(2300);
    while (link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_expiry) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_FALSE(link.clock_sync_valid());
    rejected.attitude_valid = true;
    rejected.status_flags = 1u << 7;
    write_all(master_fd, sf2::protocol::encode_state(rejected, 12, base_ec + 20000u));
    for (int index = 0;
      index < 100 && link.counters().post_lock_unsynced_state_frames < 1; ++index)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(link.counters().post_lock_unsynced_state_frames, 1u);
    ASSERT_EQ(link.counters().unsafe_rejected_state_frames, 4u);
    publisher.stop();
    link.stop_reader();
    const auto tx_before_final_audit = link.counters().reference_frames;
    const auto tail = publisher.stop_and_drain_records();
    ASSERT_EQ(tail.size(), 2u);
    ASSERT_TRUE(tail.back().state_sample.has_value());
    EXPECT_EQ(tail.back().state_sample->sequence, 11u);
    EXPECT_EQ(tail.back().link_state_frames_total, 2u);
    EXPECT_EQ(tail.back().link_duplicate_state_frames_total, 1u);
    EXPECT_EQ(tail.back().link_reordered_state_frames_total, 1u);
    EXPECT_EQ(tail.back().link_decode_invalid_state_frames_total, 1u);
    EXPECT_EQ(tail.back().link_post_lock_unsynced_state_frames_total, 1u);
    EXPECT_EQ(tail.back().link_unsafe_rejected_state_frames_total, 4u);
    EXPECT_FALSE(tail.back().reference_sent);
    EXPECT_EQ(link.counters().reference_frames, tx_before_final_audit);
    EXPECT_TRUE(publisher.stop_and_drain_records().empty());
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, PublisherRefreshesHoldFromLatestFreshState)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto sync_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());

    auto state = tracking_state();
    state.yaw_rad = 1.2;
    state.pitch_down_rad = -0.3;
    write_all(
      master_fd,
      sf2::protocol::encode_state(state, 50, vision_now_us() + 1000u));
    const auto state_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.latest_state_sample().has_value() &&
           std::chrono::steady_clock::now() < state_deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.latest_state_sample().has_value());

    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, true, std::chrono::milliseconds(10), false);
    auto historical_hold = tracking_reference();
    historical_hold.target_valid = false;
    historical_hold.yaw_rad = -2.2;
    historical_hold.pitch_down_rad = 0.31;
    publisher.update({historical_hold, vision_now_us(), -1});
    ASSERT_TRUE(publisher.publish_once().reference_sent);

    std::optional<sf2::protocol::GimbalReference> decoded;
    for (int i = 0; i < 20 && !decoded.has_value(); ++i) {
      const auto frame = read_frame(master_fd);
      ASSERT_TRUE(frame.has_value());
      if (frame->message_type == GIMBAL_V3_MSG_REFERENCE) {
        decoded = sf2::protocol::decode_reference(
          std::span<const std::uint8_t>(frame->bytes, frame->size));
      }
    }
    ASSERT_TRUE(decoded.has_value());
    EXPECT_FALSE(decoded->target_valid);
    EXPECT_NEAR(decoded->yaw_rad, state.yaw_rad, 1e-6);
    EXPECT_NEAR(decoded->pitch_down_rad, state.pitch_down_rad, 1e-6);
    EXPECT_NE(decoded->yaw_rad, historical_hold.yaw_rad);
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, RateLimitedPublisherTraceInvalidatesCommandDependentFields)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    const auto sent = publisher.publish_once();
    ASSERT_TRUE(sent.reference_sent);
    ASSERT_TRUE(sent.sent_reference.has_value());
    EXPECT_DOUBLE_EQ(sent.sent_reference->yaw_rad, tracking_reference().yaw_rad);

    const auto limited = publisher.publish_once();
    EXPECT_FALSE(limited.reference_sent);
    EXPECT_EQ(limited.send_status, sf2::io::GimbalV3SendStatus::rate_limited);
    sf2::app::DebugFrameState debug;
    sf2::app::populate_v3_debug(debug, limited);
    EXPECT_FALSE(debug.v3_reference_sent);
    EXPECT_EQ(
      debug.v3_send_status,
      static_cast<int>(sf2::io::GimbalV3SendStatus::rate_limited));
    EXPECT_TRUE(std::isnan(debug.v3_pose_epoch));
    EXPECT_TRUE(std::isnan(debug.v3_command_sequence));
    EXPECT_TRUE(std::isnan(debug.v3_yaw_ref_rad));
    EXPECT_TRUE(std::isnan(debug.v3_yaw_error_rad));
  }
  ::close(master_fd);
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, FailedPublisherTraceInvalidatesCommandDependentFields)
{
  const auto path = write_fire_config();
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    sf2::tracking::FireController controller(path);
    sf2::app::V3CommandPublisher publisher(
      link, controller, false, std::chrono::milliseconds(10), false);
    publisher.update({tracking_reference(), vision_now_us(), 3});
    ::close(master_fd);
    master_fd = -1;

    const auto failed = publisher.publish_once();
    EXPECT_FALSE(failed.reference_sent);
    EXPECT_EQ(failed.send_status, sf2::io::GimbalV3SendStatus::failed);
    sf2::app::DebugFrameState debug;
    sf2::app::populate_v3_debug(debug, failed);
    EXPECT_FALSE(debug.v3_reference_sent);
    EXPECT_TRUE(std::isnan(debug.v3_pose_epoch));
    EXPECT_TRUE(std::isnan(debug.v3_command_sequence));
    EXPECT_TRUE(std::isnan(debug.v3_yaw_ref_rad));
    EXPECT_TRUE(std::isnan(debug.v3_yaw_error_rad));
  }
  if (master_fd >= 0) {
    ::close(master_fd);
  }
  ::close(slave_fd);
  std::filesystem::remove(path);
}

TEST(V3RuntimePolicy, SendTransactionClearsFireWhenSyncExpires)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    ASSERT_EQ(request_frame->message_type, GIMBAL_V3_MSG_SYNC_REQUEST);
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());
    std::this_thread::sleep_for(std::chrono::milliseconds(2050));
    ASSERT_FALSE(link.clock_sync_valid());

    auto reference = tracking_reference();
    reference.fire_request = true;
    const auto result = link.send_checked(reference, vision_now_us());
    ASSERT_TRUE(result.sent());
    EXPECT_FALSE(result.reference.time_sync_valid);
    EXPECT_FALSE(result.reference.fire_request);

    std::optional<sf2::protocol::GimbalReference> decoded;
    for (int i = 0; i < 20 && !decoded.has_value(); ++i) {
      const auto frame = read_frame(master_fd);
      ASSERT_TRUE(frame.has_value());
      if (frame->message_type == GIMBAL_V3_MSG_REFERENCE) {
        decoded = sf2::protocol::decode_reference(
          std::span<const std::uint8_t>(frame->bytes, frame->size));
      }
    }
    ASSERT_TRUE(decoded.has_value());
    EXPECT_FALSE(decoded->time_sync_valid);
    EXPECT_FALSE(decoded->fire_request);
  }
  ::close(master_fd);
  ::close(slave_fd);
}

TEST(V3RuntimePolicy, SendClearsFireWhenSyncWouldExpireDuringBoundedWrite)
{
  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);
  {
    sf2::io::GimbalV3Link link(slave_name, 115200);
    const auto request_frame = read_frame(master_fd);
    ASSERT_TRUE(request_frame.has_value());
    const auto request = sf2::protocol::decode_sync_request(
      std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
    ASSERT_TRUE(request.has_value());
    const sf2::protocol::SyncResponse response{
      request->sync_id, request->t1_vision_us, request->t1_vision_us + 1000u,
      vision_now_us() + 1000u};
    write_all(
      master_fd,
      sf2::protocol::encode_sync_response(response, 2, response.t3_ec_send_us));
    const auto sync_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!link.clock_sync_valid() && std::chrono::steady_clock::now() < sync_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(link.clock_sync_valid());
    while (link.clock_sync_remaining_us() > 15000) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GT(link.clock_sync_remaining_us(), 0);
    ASSERT_TRUE(link.clock_sync_valid());
    ASSERT_GT(fill_pty_output(slave_fd), 0u);

    std::optional<gimbal_v3_frame_t> wire_frame;
    std::thread drain([&] {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      gimbal_v3_parser_t parser{};
      gimbal_v3_parser_init(&parser);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      while (std::chrono::steady_clock::now() < deadline) {
        std::array<std::uint8_t, 512> bytes{};
        const auto count = ::read(master_fd, bytes.data(), bytes.size());
        if (count <= 0) {
          continue;
        }
        for (ssize_t index = 0; index < count; ++index) {
          gimbal_v3_frame_t frame{};
          if (gimbal_v3_parser_feed_byte(
              &parser, bytes[static_cast<std::size_t>(index)], &frame) &&
              frame.message_type == GIMBAL_V3_MSG_REFERENCE)
          {
            wire_frame = frame;
            return;
          }
        }
      }
    });
    auto reference = tracking_reference();
    reference.fire_request = true;
    const auto started = std::chrono::steady_clock::now();
    const auto result = link.send_checked(reference, vision_now_us());
    const auto elapsed = std::chrono::steady_clock::now() - started;
    drain.join();

    ASSERT_TRUE(result.sent());
    EXPECT_LT(elapsed, std::chrono::milliseconds(10));
    EXPECT_FALSE(result.reference.time_sync_valid);
    EXPECT_FALSE(result.reference.fire_request);
    ASSERT_TRUE(wire_frame.has_value());
    ASSERT_EQ(wire_frame->message_type, GIMBAL_V3_MSG_REFERENCE);
    const auto decoded = sf2::protocol::decode_reference(
      std::span<const std::uint8_t>(wire_frame->bytes, wire_frame->size));
    ASSERT_TRUE(decoded.has_value());
    EXPECT_FALSE(decoded->fire_request);
  }
  ::close(master_fd);
  ::close(slave_fd);
}

TEST(V3RuntimePolicy, PublisherDebugExposesCoherentShadowAcceptanceSamples)
{
  sf2::app::V3PublishRecord record;
  record.transaction_sequence = 42;
  record.reference_sent = true;
  record.send_status = sf2::io::GimbalV3SendStatus::sent;
  record.sent_reference = tracking_reference();
  record.sent_reference->control_enable = false;
  record.sent_reference->fire_request = false;
  auto_aim::AimPoint evidence;
  evidence.valid = true;
  evidence.xyza = Eigen::Vector4d(3, 4, .25, 0);
  evidence.pitch_drop_rad = .04;
  record.sent_aim_point = evidence;
  record.sent_reference->velocity_valid = true;
  record.sent_reference->acceleration_valid = true;
  record.sent_reference->yaw_acceleration_rad_s2 = 0.08;
  record.sent_reference->pitch_down_acceleration_rad_s2 = -0.03;
  record.command_sequence = 19;
  sf2::io::GimbalV3StateSample state_sample;
  state_sample.state = tracking_state();
  state_sample.state.attitude = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5);
  state_sample.sequence = 88;
  state_sample.received_at =
    std::chrono::steady_clock::time_point(std::chrono::seconds(123));
  record.state_sample = state_sample;
  sf2::protocol::ControlTelemetry telemetry;
  telemetry.rx_crc_error_count = 11;
  telemetry.rx_drop_count = 12;
  telemetry.control_loop_dt_us = 1010;
  telemetry.control_loop_dt_max_us = 2240;
  telemetry.yaw_saturation_count = 3;
  telemetry.pitch_saturation_count = 4;
  telemetry.yaw_position_error_rad = 0.12;
  telemetry.pitch_down_position_error_rad = -0.03;
  telemetry.yaw_rate_error_rad_s = 0.04;
  telemetry.pitch_down_rate_error_rad_s = -0.02;
  record.telemetry = telemetry;
  sf2::io::GimbalV3TelemetrySample telemetry_sample;
  telemetry_sample.telemetry = telemetry;
  telemetry_sample.sequence = 91;
  telemetry_sample.received_at =
    std::chrono::steady_clock::time_point(std::chrono::seconds(124));
  record.telemetry_sample = telemetry_sample;
  record.link_crc_errors_total = 13;
  record.link_invalid_quaternion_frames_total = 14;
  record.link_state_frames_total = 15;
  record.link_telemetry_frames_total = 16;
  record.clock_sync_valid = true;

  sf2::app::DebugFrameState debug;
  sf2::app::populate_v3_debug(debug, record);

  EXPECT_FALSE(debug.v3_control_enable);
  EXPECT_FALSE(debug.v3_fire_request);
  EXPECT_TRUE(debug.v3_target_valid);
  EXPECT_TRUE(debug.v3_pitch_evidence_valid);
  EXPECT_DOUBLE_EQ(debug.v3_aim_planar_range_m, 5);
  EXPECT_DOUBLE_EQ(debug.v3_aim_world_z_m, .25);
  EXPECT_DOUBLE_EQ(debug.v3_aim_ballistic_pitch_down_rad, -.04);
  EXPECT_TRUE(debug.v3_velocity_valid);
  EXPECT_TRUE(debug.v3_acceleration_valid);
  EXPECT_DOUBLE_EQ(debug.v3_yaw_acc_ref_rad_s2, 0.08);
  EXPECT_DOUBLE_EQ(debug.v3_pitch_acc_ref_rad_s2, -0.03);
  EXPECT_TRUE(debug.v3_state_sample_valid);
  EXPECT_EQ(debug.v3_state_sequence, 88u);
  EXPECT_DOUBLE_EQ(debug.v3_state_time_s, 123.0);
  EXPECT_EQ(debug.v3_state_pose_epoch, state_sample.state.pose_epoch);
  EXPECT_DOUBLE_EQ(debug.v3_state_qw, 0.5);
  EXPECT_DOUBLE_EQ(debug.v3_state_qx, 0.5);
  EXPECT_DOUBLE_EQ(debug.v3_state_qy, 0.5);
  EXPECT_DOUBLE_EQ(debug.v3_state_qz, 0.5);
  EXPECT_DOUBLE_EQ(debug.v3_state_raw_q_norm, 1.0);
  EXPECT_TRUE(debug.v3_telemetry_valid);
  EXPECT_EQ(debug.v3_rx_crc_error_count, 11u);
  EXPECT_EQ(debug.v3_rx_drop_count, 12u);
  EXPECT_EQ(debug.v3_control_loop_dt_us, 1010u);
  EXPECT_EQ(debug.v3_control_loop_dt_max_us, 2240u);
  EXPECT_EQ(debug.v3_yaw_saturation_count, 3u);
  EXPECT_EQ(debug.v3_pitch_saturation_count, 4u);
  EXPECT_DOUBLE_EQ(debug.v3_yaw_position_error_rad, 0.12);
  EXPECT_DOUBLE_EQ(debug.v3_pitch_position_error_rad, -0.03);
  EXPECT_DOUBLE_EQ(debug.v3_yaw_rate_error_rad_s, 0.04);
  EXPECT_DOUBLE_EQ(debug.v3_pitch_rate_error_rad_s, -0.02);
  EXPECT_EQ(debug.v3_telemetry_sequence, 91u);
  EXPECT_DOUBLE_EQ(debug.v3_telemetry_time_s, 124.0);
  EXPECT_EQ(debug.v3_link_crc_errors_total, 13u);
  EXPECT_EQ(debug.v3_link_invalid_quaternion_frames_total, 14u);
  EXPECT_EQ(debug.v3_link_state_frames_total, 15u);
  EXPECT_EQ(debug.v3_link_telemetry_frames_total, 16u);
  EXPECT_TRUE(debug.v3_clock_sync_valid);
  debug.v3_status_flags = 1u << 7;
  sf2::app::clear_v3_transaction_debug(debug);
  EXPECT_EQ(debug.v3_status_flags, 0u);
  EXPECT_FALSE(debug.v3_pitch_evidence_valid);
  EXPECT_TRUE(std::isnan(debug.v3_aim_world_z_m));
}

TEST(V3RuntimePolicy, TraceWritesAllRequiredV3CauseAndEffectColumns)
{
  const auto stamp =
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const auto trace_path =
    (std::filesystem::temp_directory_path() / ("sf2_v3_trace_" + stamp + ".csv")).string();
  const auto config_path =
    (std::filesystem::temp_directory_path() / ("sf2_v3_trace_" + stamp + ".yaml")).string();
  {
    std::ofstream config(config_path);
    config << "trace:\n  enabled: true\n  output_path: " << trace_path
           << "\n  flush_interval: 1\n";
  }
  {
    sf2::app::FrameTraceWriter writer(config_path);
    ASSERT_TRUE(writer.enabled());
    sf2::app::FrameTrace trace;
    trace.v3_event_new = true;
    trace.v3_transaction_sequence = 99;
    trace.v3_dropped_events_total = 2;
    trace.v3_send_status = static_cast<int>(sf2::io::GimbalV3SendStatus::sent);
    trace.v3_reference_sent = true;
    trace.v3_control_enable = false;
    trace.v3_fire_request = false;
    trace.v3_pose_epoch = 7;
    trace.v3_reference_time_ec_us = 123456u;
    trace.v3_command_sequence = 19;
    trace.v3_yaw_ref_rad = 1.25;
    trace.v3_pitch_ref_rad = -0.2;
    trace.v3_target_valid = true;
    trace.v3_pitch_evidence_valid = true;
    trace.v3_aim_planar_range_m = 5;
    trace.v3_aim_world_z_m = .25;
    trace.v3_aim_ballistic_pitch_down_rad = -.04;
    trace.v3_velocity_valid = true;
    trace.v3_acceleration_valid = true;
    trace.v3_yaw_acc_ref_rad_s2 = 0.08;
    trace.v3_pitch_acc_ref_rad_s2 = -0.03;
    trace.v3_yaw_actual_rad = 1.24;
    trace.v3_pitch_actual_rad = -0.195;
    trace.v3_yaw_error_rad = 0.01;
    trace.v3_pitch_error_rad = -0.005;
    trace.v3_yaw_output_permille = 125.0;
    trace.v3_pitch_output_permille = -75.0;
    trace.v3_command_age_ms = 10;
    trace.v3_status_flags = kImuValid | kTargetActive;
    trace.v3_state_sample_valid = true;
    trace.v3_state_sequence = 88;
    trace.v3_state_time_s = 123.0;
    trace.v3_state_pose_epoch = 7;
    trace.v3_state_qw = 0.5;
    trace.v3_state_qx = 0.5;
    trace.v3_state_qy = 0.5;
    trace.v3_state_qz = 0.5;
    trace.v3_state_raw_q_norm = 1.0;
    trace.v3_telemetry_valid = true;
    trace.v3_rx_crc_error_count = 11;
    trace.v3_rx_drop_count = 12;
    trace.v3_telemetry_sequence = 91;
    trace.v3_telemetry_time_s = 124.0;
    trace.v3_control_loop_dt_us = 1010;
    trace.v3_control_loop_dt_max_us = 2240;
    trace.v3_yaw_saturation_count = 3;
    trace.v3_pitch_saturation_count = 4;
    trace.v3_yaw_position_error_rad = 0.12;
    trace.v3_pitch_position_error_rad = -0.03;
    trace.v3_yaw_rate_error_rad_s = 0.04;
    trace.v3_pitch_rate_error_rad_s = -0.02;
    trace.v3_link_crc_errors_total = 13;
    trace.v3_link_invalid_quaternion_frames_total = 14;
    trace.v3_link_duplicate_state_frames_total = 15;
    trace.v3_link_reordered_state_frames_total = 16;
    trace.v3_link_decode_invalid_state_frames_total = 17;
    trace.v3_link_post_lock_unsynced_state_frames_total = 18;
    trace.v3_link_unsafe_rejected_state_frames_total = 19;
    trace.v3_link_state_frames_total = 1;
    trace.v3_link_telemetry_frames_total = 1;
    trace.v3_clock_offset_us = 1000.0;
    trace.v3_clock_rtt_us = 300.0;
    trace.v3_clock_sync_valid = true;
    writer.write(trace);
    sf2::app::DebugFrameState ordinary_debug;
    ordinary_debug.status = "TRACKING";
    ordinary_debug.v3_status_flags = 1u << 7;
    sf2::app::clear_v3_transaction_debug(ordinary_debug);
    writer.write(sf2::app::FrameTrace::build(
      cv::Size{}, std::chrono::steady_clock::now(), {},
      sf2::protocol::AimPacketCommand{}, sf2::tracking::TrackResult{}, ordinary_debug));
    sf2::io::GimbalV3LinkCounters final_counters;
    final_counters.state_frames = 1;
    final_counters.telemetry_frames = 1;
    final_counters.duplicate_state_frames = 15;
    final_counters.reordered_state_frames = 16;
    final_counters.decode_invalid_state_frames = 17;
    final_counters.post_lock_unsynced_state_frames = 18;
    final_counters.unsafe_rejected_state_frames = 19;
    writer.write_completion_marker(final_counters);
    writer.flush();
  }

  std::ifstream stream(trace_path);
  std::string header;
  std::string row;
  ASSERT_TRUE(std::getline(stream, header));
  ASSERT_TRUE(std::getline(stream, row));
  std::string ordinary_row;
  ASSERT_TRUE(std::getline(stream, ordinary_row));
  std::string completion_row;
  ASSERT_TRUE(std::getline(stream, completion_row));
  std::string after_completion;
  EXPECT_FALSE(static_cast<bool>(std::getline(stream, after_completion)));
  const std::vector<std::string> required{
    "v3_event_new", "v3_transaction_sequence", "v3_dropped_events_total",
    "v3_send_status", "v3_reference_sent", "v3_control_enable", "v3_fire_request",
    "v3_pose_epoch", "v3_reference_time_ec_us", "v3_command_sequence",
    "v3_yaw_ref_rad", "v3_pitch_ref_rad", "v3_yaw_rate_ref_rad_s",
    "v3_pitch_rate_ref_rad_s", "v3_velocity_valid", "v3_acceleration_valid",
    "v3_yaw_acc_ref_rad_s2", "v3_pitch_acc_ref_rad_s2",
    "v3_yaw_actual_rad", "v3_pitch_actual_rad",
    "v3_yaw_rate_actual_rad_s", "v3_pitch_rate_actual_rad_s", "v3_yaw_error_rad",
    "v3_pitch_error_rad", "v3_yaw_output_permille", "v3_pitch_output_permille",
    "v3_command_age_ms", "v3_status_flags",
    "v3_state_sample_valid", "v3_state_sequence", "v3_state_time_s",
    "v3_state_pose_epoch", "v3_state_qw", "v3_state_qx", "v3_state_qy", "v3_state_qz",
    "v3_state_raw_q_norm",
    "v3_telemetry_valid", "v3_telemetry_sequence", "v3_telemetry_time_s",
    "v3_control_loop_dt_us", "v3_control_loop_dt_max_us",
    "v3_yaw_saturation_count", "v3_pitch_saturation_count",
    "v3_yaw_position_error_rad", "v3_pitch_position_error_rad",
    "v3_yaw_rate_error_rad_s", "v3_pitch_rate_error_rad_s",
    "v3_rx_crc_error_count", "v3_rx_drop_count",
    "v3_link_crc_errors_total", "v3_link_invalid_quaternion_frames_total",
    "v3_link_duplicate_state_frames_total", "v3_link_reordered_state_frames_total",
    "v3_link_decode_invalid_state_frames_total",
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_unsafe_rejected_state_frames_total",
    "v3_link_state_frames_total", "v3_link_telemetry_frames_total",
    "v3_clock_offset_us", "v3_clock_rtt_us", "v3_clock_sync_valid",
    "v3_trace_complete"};
  for (const auto & column : required) {
    EXPECT_NE(header.find(column), std::string::npos) << column;
  }
  EXPECT_EQ(std::count(header.begin(), header.end(), ','), std::count(row.begin(), row.end(), ','));
  std::vector<std::string> columns;
  std::vector<std::string> values;
  std::vector<std::string> marker_values;
  std::vector<std::string> ordinary_values;
  std::istringstream header_stream(header);
  std::istringstream row_stream(row);
  std::istringstream marker_stream(completion_row);
  std::istringstream ordinary_stream(ordinary_row);
  std::string cell;
  while (std::getline(header_stream, cell, ',')) {
    columns.push_back(cell);
  }
  while (std::getline(row_stream, cell, ',')) {
    values.push_back(cell);
  }
  while (std::getline(marker_stream, cell, ',')) {
    marker_values.push_back(cell);
  }
  while (std::getline(ordinary_stream, cell, ',')) {
    ordinary_values.push_back(cell);
  }
  ASSERT_EQ(columns.size(), values.size());
  ASSERT_EQ(columns.size(), marker_values.size());
  ASSERT_EQ(columns.size(), ordinary_values.size());
  const auto value_for = [&](const std::string & name) {
    const auto found = std::find(columns.begin(), columns.end(), name);
    EXPECT_NE(found, columns.end()) << name;
    return found == columns.end() ? std::string{} : values[std::distance(columns.begin(), found)];
  };
  EXPECT_EQ(value_for("v3_transaction_sequence"), "99");
  EXPECT_EQ(value_for("v3_state_sequence"), "88");
  EXPECT_EQ(value_for("v3_state_raw_q_norm"), "1.000000");
  EXPECT_EQ(value_for("v3_telemetry_sequence"), "91");
  EXPECT_EQ(value_for("v3_velocity_valid"), "1");
  EXPECT_EQ(value_for("v3_acceleration_valid"), "1");
  EXPECT_EQ(value_for("v3_yaw_acc_ref_rad_s2"), "0.080000");
  EXPECT_EQ(value_for("v3_pitch_acc_ref_rad_s2"), "-0.030000");
  EXPECT_EQ(value_for("v3_telemetry_time_s"), "124.000000");
  EXPECT_EQ(value_for("v3_control_loop_dt_us"), "1010");
  EXPECT_EQ(value_for("v3_control_loop_dt_max_us"), "2240");
  EXPECT_EQ(value_for("v3_yaw_saturation_count"), "3");
  EXPECT_EQ(value_for("v3_pitch_saturation_count"), "4");
  EXPECT_EQ(value_for("v3_yaw_position_error_rad"), "0.120000");
  EXPECT_EQ(value_for("v3_pitch_position_error_rad"), "-0.030000");
  EXPECT_EQ(value_for("v3_yaw_rate_error_rad_s"), "0.040000");
  EXPECT_EQ(value_for("v3_pitch_rate_error_rad_s"), "-0.020000");
  EXPECT_EQ(value_for("v3_trace_complete"), "0");
  EXPECT_EQ(value_for("v3_target_valid"), "1");
  EXPECT_EQ(value_for("v3_pitch_evidence_valid"), "1");
  EXPECT_EQ(value_for("v3_aim_planar_range_m"), "5.000000");
  EXPECT_EQ(value_for("v3_aim_world_z_m"), "0.250000");
  EXPECT_EQ(value_for("v3_aim_ballistic_pitch_down_rad"), "-0.040000");
  EXPECT_EQ(value_for("v3_link_crc_errors_total"), "13");
  EXPECT_EQ(value_for("v3_link_invalid_quaternion_frames_total"), "14");
  EXPECT_EQ(value_for("v3_link_duplicate_state_frames_total"), "15");
  EXPECT_EQ(value_for("v3_link_reordered_state_frames_total"), "16");
  EXPECT_EQ(value_for("v3_link_decode_invalid_state_frames_total"), "17");
  EXPECT_EQ(value_for("v3_link_post_lock_unsynced_state_frames_total"), "18");
  EXPECT_EQ(value_for("v3_link_unsafe_rejected_state_frames_total"), "19");
  EXPECT_EQ(value_for("v3_link_state_frames_total"), "1");
  EXPECT_EQ(value_for("v3_link_telemetry_frames_total"), "1");
  EXPECT_EQ(value_for("v3_clock_sync_valid"), "1");
  EXPECT_EQ(completion_row.substr(completion_row.rfind(',') + 1), "1");
  const auto marker_value_for = [&](const std::string & name) {
    const auto found = std::find(columns.begin(), columns.end(), name);
    EXPECT_NE(found, columns.end()) << name;
    return found == columns.end() ? std::string{} :
      marker_values[std::distance(columns.begin(), found)];
  };
  EXPECT_EQ(marker_value_for("status"), "\"SHUTDOWN_COMPLETE\"");
  EXPECT_EQ(marker_value_for("v3_event_new"), "0");
  EXPECT_EQ(marker_value_for("v3_link_state_frames_total"), "1");
  EXPECT_EQ(marker_value_for("v3_link_telemetry_frames_total"), "1");
  EXPECT_EQ(marker_value_for("v3_link_duplicate_state_frames_total"), "15");
  EXPECT_EQ(marker_value_for("v3_link_reordered_state_frames_total"), "16");
  EXPECT_EQ(marker_value_for("v3_link_decode_invalid_state_frames_total"), "17");
  EXPECT_EQ(marker_value_for("v3_link_post_lock_unsynced_state_frames_total"), "18");
  EXPECT_EQ(marker_value_for("v3_link_unsafe_rejected_state_frames_total"), "19");
  EXPECT_EQ(marker_value_for("v3_status_flags"), "0");
  const auto status_column = std::find(columns.begin(), columns.end(), "v3_status_flags");
  ASSERT_NE(status_column, columns.end());
  EXPECT_EQ(ordinary_values[std::distance(columns.begin(), status_column)], "0");
  std::filesystem::remove(config_path);
  std::filesystem::remove(trace_path);
}

}  // namespace
