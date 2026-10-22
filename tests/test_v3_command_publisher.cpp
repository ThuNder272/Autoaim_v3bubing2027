#include "app/v3_command_publisher.hpp"

#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <thread>

#include <fcntl.h>
#include <pty.h>
#include <unistd.h>

#include <fstream>
#include <gtest/gtest.h>

#include "gimbal_v3_lite_wire.h"
#include "io/gimbal_v3_lite_runtime_link.hpp"
#include "protocol/gimbal_v3_lite.hpp"
#include "tracking/fire_controller.hpp"

namespace
{
using namespace std::chrono_literals;

constexpr double kAimYawRad = 16.0 * std::numbers::pi / 180.0;
constexpr double kGimbalYawRad = 14.0 * std::numbers::pi / 180.0;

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

// Drives the real publisher against a PTY-backed V3-lite link so that grace
// behavior is observed on the same transaction path the robot uses.
class V3CommandPublisherGrace : public ::testing::Test
{
protected:
  int master = -1;
  int slave = -1;
  char port_name[128]{};
  std::string fire_config_path;
  std::unique_ptr<sf2::io::GimbalV3LiteRuntimeLink> link;
  std::unique_ptr<sf2::tracking::FireController> fire_controller;
  std::unique_ptr<sf2::app::V3CommandPublisher> publisher;

  void SetUp() override
  {
    fire_config_path = std::string(::testing::TempDir()) + "/sf2_publisher_grace_fire.yaml";
    {
      std::ofstream config(fire_config_path);
      ASSERT_TRUE(config.good());
      config << "serial:\n  state_timeout_ms: 50\n"
                "fire:\n  enabled: true\n  stable_frames: 1\n"
                "  yaw_tolerance_deg: 1.0\n  pitch_tolerance_deg: 1.0\n"
                "  max_gimbal_rate_dps: 1000.0\n";
    }
    ASSERT_EQ(::openpty(&master, &slave, port_name, nullptr, nullptr), 0);
    ::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
    link = std::make_unique<sf2::io::GimbalV3LiteRuntimeLink>(port_name);
    fire_controller = std::make_unique<sf2::tracking::FireController>(fire_config_path);
    create_publisher(40ms);
    sync_clock();
    feed_pose(kGimbalYawRad, 0u);
  }

  void TearDown() override
  {
    publisher.reset();
    fire_controller.reset();
    link.reset();
    ::close(master);
    ::close(slave);
    std::remove(fire_config_path.c_str());
  }

  void create_publisher(const std::chrono::milliseconds aim_grace_timeout)
  {
    publisher = std::make_unique<sf2::app::V3CommandPublisher>(
      *link, *fire_controller, true, 10ms, false, 50ms, 100ms,
      std::function<void()>{}, 128, aim_grace_timeout);
  }

  void sync_clock()
  {
    for (int sample = 0; sample < 3; ++sample) {
      std::optional<gimbal_v3_lite_frame_t> request_frame;
      do {
        request_frame = read_frame(master);
        ASSERT_TRUE(request_frame.has_value());
      } while (request_frame->message_type != GIMBAL_V3_LITE_MSG_SYNC_REQUEST);
      const auto request = sf2::protocol::decode_lite_sync_request(
        std::span<const std::uint8_t>(request_frame->bytes, request_frame->size));
      ASSERT_TRUE(request.has_value());
      write_all(master, sf2::protocol::encode_lite_sync_response(
        {request->sync_id, request->t1_vision_us,
          request->t1_vision_us + 1000u, now_us() + 1000u}));
    }
    for (int i = 0; i < 200 && !link->clock_sync_valid(); ++i) {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(link->clock_sync_valid());
  }

  void feed_pose(const double yaw_rad, const std::uint16_t acknowledged_command)
  {
    sf2::protocol::GimbalPoseState pose;
    pose.control_mode = GIMBAL_V3_LITE_MODE_TRACK;
    pose.status_flags =
      GIMBAL_V3_LITE_STATUS_IMU_VALID | GIMBAL_V3_LITE_STATUS_ZERO_READY |
      GIMBAL_V3_LITE_STATUS_AUTO_ENABLED;
    pose.pose_epoch = 7u;
    pose.ack_command_sequence = acknowledged_command;
    pose.command_age_ms = 10u;
    pose.attitude_valid = true;
    pose.attitude = Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ());
    pose.sample_time_ec_us = now_us();
    write_all(master, sf2::protocol::encode_pose(pose));
    const auto expected_sequence = static_cast<std::uint16_t>(pose.sample_time_ec_us);
    for (int i = 0; i < 200; ++i) {
      const auto sample = link->latest_state_sample();
      if (sample && sample->sequence == expected_sequence) return;
      std::this_thread::sleep_for(1ms);
    }
    FAIL() << "fed pose was not observed on the link";
  }

  sf2::app::V3CommandSnapshot aim_snapshot(
    const double yaw_rad, const bool fire_inhibited = false) const
  {
    sf2::app::V3CommandSnapshot snapshot;
    snapshot.reference.pose_epoch = 7u;
    snapshot.reference.control_enable = true;
    snapshot.reference.target_valid = true;
    snapshot.reference.time_sync_valid = true;
    snapshot.reference.yaw_rad = yaw_rad;
    snapshot.vision_time_us = now_us();
    snapshot.target_id = 3;
    snapshot.fire_inhibited = fire_inhibited;
    return snapshot;
  }

  sf2::app::V3PublishRecord paced_publish()
  {
    std::this_thread::sleep_for(12ms);
    return publisher->publish_once();
  }

  const sf2::protocol::GimbalReference & sent(const sf2::app::V3PublishRecord & record) const
  {
    EXPECT_TRUE(record.reference_sent);
    return *record.sent_reference;
  }

  // Publishes until the FIRE bit arms (gimbal on target, each command acked).
  sf2::app::V3PublishRecord arm_fire(const double yaw_rad)
  {
    publisher->update(aim_snapshot(yaw_rad));
    auto record = paced_publish();
    for (int i = 0; i < 6 && !(record.reference_sent && sent(record).fire_request); ++i) {
      feed_pose(yaw_rad, record.command_sequence);
      record = paced_publish();
    }
    EXPECT_TRUE(record.reference_sent);
    EXPECT_TRUE(sent(record).fire_request) << "fire should arm while steadily on target";
    return record;
  }
};

// A pose blip shorter than the grace window keeps the last valid aim angles on
// the wire (valid=1, FIRE=0); once the window lapses with no fresh aim the
// publisher falls back to the fresh gimbal attitude with valid=0.
TEST_F(V3CommandPublisherGrace, BriefPoseLossHoldsLastAimAndExpiresToAttitudeFill)
{
  publisher->update(aim_snapshot(kAimYawRad));
  const auto aimed = paced_publish();
  EXPECT_TRUE(sent(aimed).target_valid);
  EXPECT_NEAR(sent(aimed).yaw_rad, kAimYawRad, 1e-4);
  EXPECT_FALSE(sent(aimed).fire_request);

  publisher->hold_last_aim();
  const auto held = paced_publish();
  EXPECT_TRUE(sent(held).target_valid);
  EXPECT_NEAR(sent(held).yaw_rad, kAimYawRad, 1e-4);
  EXPECT_FALSE(sent(held).fire_request);

  std::this_thread::sleep_for(30ms);
  feed_pose(kGimbalYawRad, 0u);
  const auto fill_yaw = link->latest_tracking_sample()->state.yaw_rad;
  const auto expired = paced_publish();
  EXPECT_FALSE(sent(expired).target_valid);
  EXPECT_FALSE(sent(expired).fire_request);
  EXPECT_NEAR(sent(expired).yaw_rad, fill_yaw, 2e-3);
}

// Refreshing an unchanged aim must keep fire continuity: consecutive frames
// with identical wire content take the fast refresh path instead of resetting
// fire readiness (regression guard for the pose_epoch-free wire identity).
TEST_F(V3CommandPublisherGrace, IdenticalAimRefreshKeepsFireArmed)
{
  const auto armed = arm_fire(kAimYawRad);
  publisher->update(aim_snapshot(kAimYawRad));
  feed_pose(kAimYawRad, armed.command_sequence);
  const auto refreshed = paced_publish();
  EXPECT_TRUE(sent(refreshed).target_valid);
  EXPECT_TRUE(sent(refreshed).fire_request) << "identical refresh must not reset fire";
}

// While every fire precondition still holds, entering the grace window must
// force the FIRE bit to zero even though the aim stays valid.
TEST_F(V3CommandPublisherGrace, GraceHoldForcesFireOffWhileOnTarget)
{
  create_publisher(500ms);
  feed_pose(kGimbalYawRad, 0u);
  const auto armed = arm_fire(kAimYawRad);

  publisher->update(aim_snapshot(kAimYawRad));
  publisher->hold_last_aim();
  feed_pose(kAimYawRad, armed.command_sequence);
  const auto held = paced_publish();
  EXPECT_TRUE(sent(held).target_valid);
  EXPECT_NEAR(sent(held).yaw_rad, kAimYawRad, 1e-4);
  EXPECT_FALSE(sent(held).fire_request) << "grace window must clear the FIRE bit";
}

// A predicted (unobserved) aim must suppress the FIRE bit even while every
// fire precondition still holds; a fresh observed aim re-arms it.
TEST_F(V3CommandPublisherGrace, FireInhibitedSnapshotSuppressesFireBit)
{
  const auto armed = arm_fire(kAimYawRad);

  publisher->update(aim_snapshot(kAimYawRad, true));
  feed_pose(kAimYawRad, armed.command_sequence);
  const auto inhibited = paced_publish();
  EXPECT_TRUE(sent(inhibited).target_valid);
  EXPECT_NEAR(sent(inhibited).yaw_rad, kAimYawRad, 1e-4);
  EXPECT_FALSE(sent(inhibited).fire_request) << "fire-inhibited snapshot must not fire";

  auto record = inhibited;
  for (int i = 0; i < 4 && !record.sent_reference->fire_request; ++i) {
    feed_pose(kAimYawRad, record.command_sequence);
    publisher->update(aim_snapshot(kAimYawRad, false));
    record = paced_publish();
    ASSERT_TRUE(record.reference_sent);
  }
  EXPECT_TRUE(record.sent_reference->fire_request)
    << "observed aim with identical angles must re-arm fire";
}

// A fresh aim after the pose recovers replaces the held aim immediately.
TEST_F(V3CommandPublisherGrace, UpdateAfterGraceHoldResumesAimTracking)
{
  publisher->update(aim_snapshot(kAimYawRad));
  const auto aimed = paced_publish();
  EXPECT_NEAR(sent(aimed).yaw_rad, kAimYawRad, 1e-4);

  publisher->hold_last_aim();
  feed_pose(kGimbalYawRad, 0u);
  const auto held = paced_publish();
  EXPECT_NEAR(sent(held).yaw_rad, kAimYawRad, 1e-4);

  publisher->update(aim_snapshot(kAimYawRad + 0.02));
  const auto resumed = paced_publish();
  EXPECT_TRUE(sent(resumed).target_valid);
  EXPECT_NEAR(sent(resumed).yaw_rad, kAimYawRad + 0.02, 1e-4);
}

// Hard clear must not be deferred by the grace window.
TEST_F(V3CommandPublisherGrace, HardClearDuringGraceHoldDropsAimImmediately)
{
  publisher->update(aim_snapshot(kAimYawRad));
  const auto aimed = paced_publish();
  EXPECT_TRUE(sent(aimed).target_valid);

  publisher->hold_last_aim();
  publisher->clear();
  feed_pose(kGimbalYawRad, 0u);
  const auto fill_yaw = link->latest_tracking_sample()->state.yaw_rad;
  const auto cleared = paced_publish();
  EXPECT_FALSE(sent(cleared).target_valid);
  EXPECT_FALSE(sent(cleared).fire_request);
  EXPECT_NEAR(sent(cleared).yaw_rad, fill_yaw, 2e-3);
}
}  // namespace
