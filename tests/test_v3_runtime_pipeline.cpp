#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <opencv2/imgproc.hpp>

#include "app/v3_tracking_session.hpp"
#include "solver.hpp"
#include "tracking/bridge_config.hpp"

namespace
{
using namespace std::chrono_literals;
using sf2::app::V3FrameContext;
using sf2::app::V3TrackingUpdate;

class V3RuntimePipeline : public ::testing::Test
{
protected:
  std::string path, flat;
  std::unique_ptr<sf2::tracking::AutoAimBridge> bridge;
  std::unique_ptr<sf2::app::V3TrackingSession> session;
  cv::Mat image{640, 640, CV_8UC3, cv::Scalar(11, 22, 33)};
  std::vector<sf2::vision::Detection2D> detections;
  V3FrameContext context;
  std::uint64_t id = 0;

  void SetUp() override
  {
    path = (std::filesystem::temp_directory_path() / ("sf2_pipeline_" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".yaml")).string();
    std::ofstream stream(path);
    stream << "pnp:\n  camera_matrix: [1400, 0, 320, 0, 1400, 320, 0, 0, 1]\n"
      "  dist_coeffs: [0, 0, 0, 0, 0]\n  max_pnp_error: 5\n  use_detector_corners: true\n"
      "auto_aim:\n  enemy_color: blue\n  min_detect_count: 1\n  tracking_frame: aim_world\n"
      "  enable_velocity_feedforward: false\n  enable_acceleration_feedforward: false\n"
      "serial:\n  protocol: absolute_inertial_v3_lite_v1\n"
      "  control_enable: false\n";
    stream.close();
    flat = sf2::tracking::config::create_flattened_config(path, "");
    auto_aim::Solver solver(flat);
    solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
    const auto points = solver.reproject_armor({2, 0, 0}, 0,
      auto_aim::ArmorType::small, auto_aim::ArmorName::three);
    sf2::vision::Detection2D detection;
    detection.bbox = cv::boundingRect(points);
    detection.has_corners = true;
    std::copy(points.begin(), points.end(), detection.corners.begin());
    detection.confidence = 1;
    detection.color_id = 0;
    detection.num_id = 3;
    detections.push_back(detection);
    bridge = std::make_unique<sf2::tracking::AutoAimBridge>(path);
    session = std::make_unique<sf2::app::V3TrackingSession>(*bridge);
    context.now = std::chrono::steady_clock::now();
    context.clock_sync_valid = true;
    context.clock_generation = 4;
    context.state.emplace();
    context.state->state.pose_epoch = 7;
    context.state->state.attitude_valid = true;
    context.state->state.attitude = Eigen::Quaterniond::Identity();
    context.state->state.raw_attitude_norm = 1;
    context.state->received_at = context.now;
  }
  void TearDown() override
  {
    session.reset(); bridge.reset();
    std::filesystem::remove(path); std::filesystem::remove(flat);
  }
  void advance(std::chrono::milliseconds elapsed = 10ms)
  { context.now += elapsed; context.state->received_at = context.now; }
  void enqueue(bool target = true)
  {
    session->enqueue({image, target ? detections : std::vector<sf2::vision::Detection2D>{},
      ++id, context.now, context.clock_generation, context.state->state.pose_epoch, {}}, context);
  }
  V3TrackingUpdate process(bool ready = true, std::function<V3FrameContext()> recheck = {})
  {
    return session->process(context, [&](std::uint32_t query)
      -> std::optional<sf2::io::GimbalV3Pose> {
      if (!ready) return std::nullopt;
      sf2::io::GimbalV3Pose pose;
      pose.vision_time_us = query;
      pose.pose_epoch = context.state->state.pose_epoch;
      pose.clock_generation = context.clock_generation;
      pose.attitude = context.state->state.attitude;
      pose.received_at = context.now;
      return pose;
    }, recheck ? recheck : [&] { return context; },
    [](std::uint32_t query) { return std::optional<std::uint32_t>(query + 1000); }, 23, false);
  }
  V3TrackingUpdate acquire()
  {
    V3TrackingUpdate result;
    for (int i = 0; i < 12; ++i) { advance(); enqueue(); result = process(); }
    EXPECT_TRUE(result.track.absolute_reference) << result.track.aim_block_reason << " " << result.track.tracker_state;
    EXPECT_FALSE(result.track.targets.empty());
    return result;
  }
};

TEST_F(V3RuntimePipeline, ShortUnavailablePoseHoldsLatestAttitudeAndKeepsTarget)
{
  acquire();
  for (int i = 0; i < 3; ++i) {
    advance(); enqueue(); const auto waiting = process(false);
    ASSERT_TRUE(waiting.source);
    ASSERT_TRUE(waiting.track.absolute_reference);
    EXPECT_FALSE(waiting.track.absolute_reference->time_sync_valid);
    EXPECT_FALSE(waiting.track.targets.empty());
  }
  advance(); enqueue(false); const auto recovered = process();
  EXPECT_FALSE(recovered.track.targets.empty()) << "short missing-pose interval erased live EKF";
  EXPECT_EQ(session->epoch(), 7);
  EXPECT_EQ(session->epoch_resets(), 0);
  EXPECT_EQ(session->gap_resets(), 0);
}

TEST_F(V3RuntimePipeline, LongGapResetsOnceOnRecovery)
{
  acquire();
  advance(150ms); enqueue();
  const auto jumped = process(false);
  ASSERT_TRUE(jumped.source);
  EXPECT_EQ(session->gap_resets(), 1);
  advance(); enqueue(false); process();
  EXPECT_EQ(session->gap_resets(), 1);
}

TEST_F(V3RuntimePipeline, AuthoritativeEpochIncludingZeroClearsOldTargetOnce)
{
  for (auto epoch : {8, 0}) {
    acquire();
    advance(); context.state->state.pose_epoch = epoch;
    EXPECT_TRUE(session->observe(context));
    EXPECT_FALSE(session->observe(context));
    enqueue(false); const auto result = process();
    EXPECT_TRUE(result.track.targets.empty());
    EXPECT_FALSE(result.track.absolute_reference);
    EXPECT_EQ(session->epoch(), epoch);
  }
  EXPECT_EQ(session->epoch_resets(), 2);
}

TEST_F(V3RuntimePipeline, GenerationChangeClearsWorldAndPending)
{
  acquire(); advance(); enqueue();
  ++context.clock_generation;
  EXPECT_TRUE(session->observe(context));
  EXPECT_EQ(session->pipeline().pending_size(), 0);
  enqueue(false); const auto result = process();
  EXPECT_TRUE(result.track.targets.empty());
  EXPECT_EQ(session->epoch_resets(), 0);
}

TEST_F(V3RuntimePipeline, RevalidationRejectsGenerationEpochAndExpiredState)
{
  for (int race = 0; race < 3; ++race) {
    acquire(); advance(); enqueue();
    const auto result = process(true, [&] {
      auto changed = context;
      if (race == 0) ++changed.clock_generation;
      if (race == 1) ++changed.state->state.pose_epoch;
      if (race == 2) changed.now += 51ms;
      return changed;
    });
    EXPECT_FALSE(result.source) << race;
    EXPECT_FALSE(result.track.absolute_reference) << race;
    EXPECT_TRUE(result.track.targets.empty()) << race;
  }
}

TEST_F(V3RuntimePipeline, HeldPoseConsumesOriginalBundleImmediately)
{
  acquire(); advance(); enqueue(); const auto source_time = context.now;
  const auto source_id = id;
  const auto held = process(false);
  ASSERT_TRUE(held.source);
  EXPECT_EQ(held.source->frame.frame_id, source_id);
  EXPECT_EQ(held.source->frame.timestamp, source_time);
  EXPECT_EQ(held.source->frame.image.at<cv::Vec3b>(0, 0), cv::Vec3b(11, 22, 33));
  ASSERT_TRUE(held.track.absolute_reference);
  EXPECT_FALSE(held.track.absolute_reference->time_sync_valid);
  image.setTo(cv::Scalar(90, 90, 90));
  auto result = held;
  for (int i = 0; i < 30; ++i) { advance(); enqueue(false); result = process(); }
  EXPECT_TRUE(result.track.targets.empty());
  EXPECT_FALSE(result.track.absolute_reference);
}

TEST_F(V3RuntimePipeline, AlreadyProcessedResultIsRejectedWhenWorldChangesBeforePublication)
{
  auto result = acquire();
  ASSERT_TRUE(result.source);
  ASSERT_TRUE(session->current(*result.source, context));
  auto changed = context;
  ++changed.clock_generation;
  EXPECT_FALSE(session->current(*result.source, changed));
  changed = context;
  changed.state->state.pose_epoch = 0;
  EXPECT_FALSE(session->current(*result.source, changed));
  changed = context;
  changed.now += 450ms;
  EXPECT_FALSE(session->current(*result.source, changed));
  changed = context;
  changed.clock_sync_valid = false;
  EXPECT_TRUE(session->current(*result.source, changed));
}

TEST_F(V3RuntimePipeline, FreshStateTracksWhenPoseCannotBeInterpolated)
{
  context.clock_sync_valid = false;
  V3TrackingUpdate held;
  for (int i = 0; i < 12; ++i) {
    advance(); enqueue();
    held = process(false);
    ASSERT_TRUE(held.source) << held.track.aim_block_reason;
  }
  ASSERT_TRUE(held.track.absolute_reference);
  EXPECT_FALSE(held.track.absolute_reference->time_sync_valid);
  EXPECT_FALSE(held.track.targets.empty());
  EXPECT_EQ(session->gap_resets(), 0u);
}

TEST_F(V3RuntimePipeline, UnavailableOrStaleStateCannotInventEpochOrAdmitNewBundle)
{
  acquire();
  auto unknown = context;
  unknown.state.reset();
  EXPECT_FALSE(session->observe(unknown));
  auto stale = context;
  stale.state->state.pose_epoch = 0;
  stale.now += 51ms;
  EXPECT_FALSE(session->observe(stale));
  EXPECT_EQ(session->epoch(), 7);
  EXPECT_EQ(session->epoch_resets(), 0);
  session->enqueue({image, detections, ++id, stale.now, 4, 0, {}}, stale);
  EXPECT_EQ(session->pipeline().pending_size(), 0);
  session->enqueue({image, detections, ++id, context.now + 1ms, 3, 7, {}}, context);
  EXPECT_EQ(session->pipeline().pending_size(), 0);
}
}  // namespace
