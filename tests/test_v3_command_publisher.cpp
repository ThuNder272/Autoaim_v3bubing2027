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

  void feed_pose(
    const double yaw_rad, const std::uint16_t acknowledged_command,
    const double pitch_down_rad = 0.0)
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
    pose.attitude =
      Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-pitch_down_rad, Eigen::Vector3d::UnitY());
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
    const double yaw_rad, const bool fire_inhibited = false,
    const double pitch_down_rad = 0.0) const
  {
    sf2::app::V3CommandSnapshot snapshot;
    snapshot.reference.pose_epoch = 7u;
    snapshot.reference.control_enable = true;
    snapshot.reference.target_valid = true;
    snapshot.reference.time_sync_valid = true;
    snapshot.reference.yaw_rad = yaw_rad;
    snapshot.reference.pitch_down_rad = pitch_down_rad;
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

// Tracking a moving/spinning armor plate updates yaw every frame; continuous
// updates on the same target_id must keep fire armed while switching target_id
// (plate switch) must immediately drop FIRE to zero.
TEST_F(V3CommandPublisherGrace, ContinuousMovingAimKeepsFireArmedUntilTargetSwitch)
{
  double yaw = kAimYawRad;
  auto record = arm_fire(yaw);
  for (int step = 1; step <= 5; ++step) {
    yaw += 0.003;  // ~0.17 deg/frame (typical 3m spin tracking)
    publisher->update(aim_snapshot(yaw));
    feed_pose(yaw, record.command_sequence);
    record = paced_publish();
    EXPECT_TRUE(sent(record).target_valid);
    EXPECT_TRUE(sent(record).fire_request)
      << "continuous aim update on same armor must keep fire armed (step=" << step << ")";
  }

  auto switched = aim_snapshot(yaw + 0.03);
  switched.target_id = 4;  // plate switch
  publisher->update(switched);
  feed_pose(yaw, record.command_sequence);
  const auto after_switch = paced_publish();
  EXPECT_TRUE(sent(after_switch).target_valid);
  EXPECT_FALSE(sent(after_switch).fire_request)
    << "switching armor target_id must immediately suppress fire";
}

// Under 0ms camera exposure lag, frames frequently hit the held_pose fallback
// whose snapshot marks time_sync_valid=false while the publisher still transmits
// with live clock sync; fire must stay armed as long as the link is clock-synced.
TEST_F(V3CommandPublisherGrace, HeldPoseSnapshotKeepsFireArmedWhileLinkClockSynced)
{
  const auto armed = arm_fire(kAimYawRad);

  auto snap = aim_snapshot(kAimYawRad);
  snap.reference.time_sync_valid = false;
  publisher->update(snap);
  feed_pose(kAimYawRad, armed.command_sequence);
  const auto record = paced_publish();
  EXPECT_TRUE(sent(record).target_valid);
  EXPECT_TRUE(sent(record).fire_request)
    << "held_pose snapshot should keep fire armed while link clock sync is valid";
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
  feed_pose(kGimbalYawRad, armed.command_sequence);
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

TEST_F(V3CommandPublisherGrace, PitchMechanicalLimitClampsWireCommandAndSuppressesFire)
{
  constexpr double kRadPerDeg = std::numbers::pi / 180.0;
  publisher->set_aim_pitch_limits(-16.0, 19.0);

  // Exceed +19 deg up (pitch_down = -45 deg): clamp to -19 deg and suppress fire even when acked on target.
  publisher->update(aim_snapshot(kAimYawRad, false, -45.0 * kRadPerDeg));
  auto rec = paced_publish();
  EXPECT_NEAR(sent(rec).pitch_down_rad, -19.0 * kRadPerDeg, 1e-3);
  EXPECT_FALSE(sent(rec).fire_request);
  for (int i = 0; i < 3; ++i) {
    feed_pose(kAimYawRad, rec.command_sequence, -19.0 * kRadPerDeg);
    rec = paced_publish();
    EXPECT_NEAR(sent(rec).pitch_down_rad, -19.0 * kRadPerDeg, 1e-3);
    EXPECT_FALSE(sent(rec).fire_request);
  }

  // Exceed -16 deg down (pitch_down = +35 deg): clamp to +16 deg and suppress fire.
  publisher->update(aim_snapshot(kAimYawRad, false, 35.0 * kRadPerDeg));
  rec = paced_publish();
  EXPECT_NEAR(sent(rec).pitch_down_rad, 16.0 * kRadPerDeg, 1e-3);
  EXPECT_FALSE(sent(rec).fire_request);
  for (int i = 0; i < 3; ++i) {
    feed_pose(kAimYawRad, rec.command_sequence, 16.0 * kRadPerDeg);
    rec = paced_publish();
    EXPECT_NEAR(sent(rec).pitch_down_rad, 16.0 * kRadPerDeg, 1e-3);
    EXPECT_FALSE(sent(rec).fire_request);
  }

  // Inside [-16, +19] deg (e.g. +10 deg up => pitch_down = -10 deg): pass through and arm fire once acked.
  publisher->update(aim_snapshot(kAimYawRad, false, -10.0 * kRadPerDeg));
  rec = paced_publish();
  EXPECT_NEAR(sent(rec).pitch_down_rad, -10.0 * kRadPerDeg, 1e-3);
  for (int i = 0; i < 6 && !sent(rec).fire_request; ++i) {
    feed_pose(kAimYawRad, rec.command_sequence, -10.0 * kRadPerDeg);
    rec = paced_publish();
  }
  EXPECT_NEAR(sent(rec).pitch_down_rad, -10.0 * kRadPerDeg, 1e-3);
  EXPECT_TRUE(sent(rec).fire_request);
}

TEST_F(V3CommandPublisherGrace, DistanceAdaptiveYawToleranceWidensCloseAndTightensFar)
{
  constexpr double kRadPerDeg = std::numbers::pi / 180.0;
  publisher.reset();
  fire_controller.reset();
  {
    std::ofstream config(fire_config_path);
    ASSERT_TRUE(config.good());
    config << "serial:\n  state_timeout_ms: 50\n"
              "fire:\n  enabled: true\n  stable_frames: 1\n"
              "  yaw_tolerance_deg: 1.0\n  yaw_tolerance_m: 0.07\n"
              "  tolerance_max_distance_m: 5.0\n  pitch_tolerance_deg: 1.0\n"
              "  max_gimbal_rate_dps: 1000.0\n";
  }
  fire_controller = std::make_unique<sf2::tracking::FireController>(fire_config_path);
  create_publisher(40ms);

  // Close target at 2.0m => atan2(0.07, 2.0) = 2.00 deg; 1.7 deg error (> 1.0 fixed) must still fire.
  auto snap_close = aim_snapshot(kAimYawRad);
  auto_aim::AimPoint ap_close;
  ap_close.valid = true;
  ap_close.xyza = {2.0, 0.0, 0.0, 0.0};
  snap_close.aim_point = ap_close;

  const double close_gimbal_yaw = kAimYawRad + 1.7 * kRadPerDeg;
  feed_pose(close_gimbal_yaw, 0u);
  publisher->update(snap_close);
  auto rec = paced_publish();
  for (int i = 0; i < 6 && !sent(rec).fire_request; ++i) {
    feed_pose(close_gimbal_yaw, rec.command_sequence);
    publisher->update(snap_close);
    rec = paced_publish();
  }
  EXPECT_TRUE(sent(rec).fire_request) << "reason=" << rec.fire_decision.block_reason;

  // Far target at 4.5m => atan2(0.07, 4.5) = 0.89 deg; 1.1 deg error must block with position_error.
  auto snap_far = aim_snapshot(kAimYawRad);
  auto_aim::AimPoint ap_far;
  ap_far.valid = true;
  ap_far.xyza = {4.5, 0.0, 0.0, 0.0};
  snap_far.aim_point = ap_far;

  const double far_gimbal_yaw = kAimYawRad + 1.1 * kRadPerDeg;
  for (int i = 0; i < 3; ++i) {
    feed_pose(far_gimbal_yaw, rec.command_sequence);
    publisher->update(snap_far);
    rec = paced_publish();
  }
  EXPECT_FALSE(sent(rec).fire_request);
  EXPECT_EQ(rec.fire_decision.block_reason, "position_error");
}

TEST_F(V3CommandPublisherGrace, FastContinuousMovingAimDoesNotFalseBlockOnOneFrameAckLag)
{
  constexpr double kRadPerDeg = std::numbers::pi / 180.0;
  publisher.reset();
  fire_controller.reset();
  {
    std::ofstream config(fire_config_path);
    ASSERT_TRUE(config.good());
    config << "serial:\n  state_timeout_ms: 50\n"
              "fire:\n  enabled: true\n  stable_frames: 1\n"
              "  yaw_tolerance_deg: 1.4\n  yaw_tolerance_m: 0.07\n"
              "  tolerance_max_distance_m: 5.0\n  pitch_tolerance_deg: 1.2\n"
              "  max_gimbal_rate_dps: 1000.0\n";
  }
  fire_controller = std::make_unique<sf2::tracking::FireController>(fire_config_path);
  create_publisher(40ms);

  auto snap_at = [&](const double yaw_rad) {
    auto snap = aim_snapshot(yaw_rad);
    auto_aim::AimPoint ap;
    ap.valid = true;
    ap.xyza = {3.3, 0.0, 0.0, 0.0};  // yaw_tol = atan2(0.07, 3.3) ~= 1.215 deg
    snap.aim_point = ap;
    return snap;
  };

  double yaw = kAimYawRad;
  feed_pose(yaw, 0u);
  publisher->update(snap_at(yaw));
  auto rec = paced_publish();
  for (int i = 0; i < 6 && !sent(rec).fire_request; ++i) {
    feed_pose(yaw, rec.command_sequence);
    publisher->update(snap_at(yaw));
    rec = paced_publish();
  }
  ASSERT_TRUE(sent(rec).fire_request) << "reason=" << rec.fire_decision.block_reason;

  // Prime a 1-frame-delayed ack pipeline:
  // acked_seq is from 2 publishes ago while new unsent reference steps -0.35 deg per publish.
  auto prev_rec = rec;
  const double step_rad = -0.35 * kRadPerDeg;
  yaw += step_rad;
  publisher->update(snap_at(yaw));
  feed_pose(sent(prev_rec).yaw_rad + 0.95 * kRadPerDeg, prev_rec.command_sequence);
  rec = paced_publish();
  ASSERT_TRUE(sent(rec).fire_request) << "reason=" << rec.fire_decision.block_reason;

  for (int i = 0; i < 4; ++i) {
    const auto acked = prev_rec;
    prev_rec = rec;
    yaw += step_rad;
    // acked_yaw - ec_yaw = -0.95 deg (within +/-1.215 deg),
    // while new_ref - ec_yaw = -1.65 deg (outside +/-1.215 deg under the old time-mismatch bug).
    feed_pose(sent(acked).yaw_rad + 0.95 * kRadPerDeg, acked.command_sequence);
    publisher->update(snap_at(yaw));
    rec = paced_publish();
    EXPECT_TRUE(sent(rec).fire_request)
      << "step=" << i << " reason=" << rec.fire_decision.block_reason;
  }

  // A sudden 4.0 deg jump on the same target_id must still suppress fire immediately.
  const auto acked = prev_rec;
  yaw -= 4.0 * kRadPerDeg;
  feed_pose(sent(acked).yaw_rad + 0.95 * kRadPerDeg, acked.command_sequence);
  publisher->update(snap_at(yaw));
  rec = paced_publish();
  EXPECT_FALSE(sent(rec).fire_request);
}
}  // namespace
