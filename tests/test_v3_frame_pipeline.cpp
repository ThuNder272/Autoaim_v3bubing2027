#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "app/v3_frame_pipeline.hpp"

namespace
{
using sf2::app::V3FrameContext;
using sf2::app::V3FramePipeline;
using sf2::app::V3PendingFrame;
using sf2::io::GimbalV3Pose;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

Clock::time_point at_us(const std::int64_t microseconds)
{
  return Clock::time_point{std::chrono::microseconds{microseconds}};
}

V3PendingFrame frame_at(const std::uint64_t id, const std::int64_t microseconds)
{
  V3PendingFrame frame;
  frame.image = cv::Mat(2, 2, CV_8UC1, cv::Scalar(17));
  frame.frame_id = id;
  frame.timestamp = at_us(microseconds);
  frame.clock_generation = 2;
  frame.pose_epoch = 7;
  frame.detector_timings.detector_total_ms = 14.5;
  frame.detector_timings.detector_pre_ms = 1.5;
  frame.detector_timings.detector_forward_ms = 11.0;
  frame.detector_timings.detector_post_ms = 2.0;
  sf2::vision::Detection2D detection;
  detection.bbox = cv::Rect(3, 5, 7, 11);
  detection.corners = {cv::Point2f(3, 5), cv::Point2f(10, 5),
    cv::Point2f(10, 16), cv::Point2f(3, 16)};
  detection.has_corners = true;
  detection.confidence = 0.9F;
  detection.quad_confidence = 0.8F;
  detection.color_id = 1;
  detection.num_id = 3;
  detection.label = "blue3";
  frame.detections.push_back(detection);
  return frame;
}

V3FrameContext context_at(const std::int64_t microseconds)
{
  V3FrameContext context;
  context.now = at_us(microseconds);
  context.clock_sync_valid = true;
  context.clock_generation = 2;
  context.state.emplace();
  context.state->state.pose_epoch = 7;
  context.state->state.attitude_valid = true;
  context.state->received_at = context.now - 1ms;
  context.state_timeout = 50ms;
  return context;
}

GimbalV3Pose pose_for(const std::uint32_t query, const Clock::time_point received_at)
{
  GimbalV3Pose pose;
  pose.pose_epoch = 7;
  pose.vision_time_us = query;
  pose.clock_generation = 2;
  pose.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()));
  pose.yaw_rad = 0.25;
  pose.pitch_down_rad = -0.1;
  pose.yaw_rate_rad_s = 0.5;
  pose.pitch_down_rate_rad_s = -0.2;
  pose.received_at = received_at;
  return pose;
}
}  // namespace

// Catches discarded pending observations, image aliasing and repeated consumption.
TEST(V3FramePipeline, LatePoseConsumesOriginalImageOnce)
{
  V3FramePipeline pipeline;
  auto source = frame_at(10, 1000000);
  pipeline.enqueue(source);
  source.image.setTo(cv::Scalar(99));  // A later display overlay must not touch the pending image.
  source.detections.front().label = "overlay";

  int calls = 0;
  const auto waiting = pipeline.take_latest_ready(
    context_at(1015000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      ++calls;
      EXPECT_EQ(query, 1000000u);
      return std::nullopt;
    });
  EXPECT_FALSE(waiting);
  EXPECT_EQ(pipeline.pending_size(), 1u);
  EXPECT_EQ(calls, 1);

  const auto ready = pipeline.take_latest_ready(
    context_at(1025000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      ++calls;
      EXPECT_EQ(query, 1000000u);
      return pose_for(1000000u, at_us(1024000));
    });
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready->frame.frame_id, 10u);
  EXPECT_EQ(ready->frame.timestamp, at_us(1000000));
  EXPECT_EQ(ready->frame.image.at<std::uint8_t>(0, 0), 17);
  ASSERT_EQ(ready->frame.detections.size(), 1u);
  const auto & detection = ready->frame.detections.front();
  EXPECT_EQ(detection.bbox, cv::Rect(3, 5, 7, 11));
  EXPECT_EQ(detection.corners[2], cv::Point2f(10, 16));
  EXPECT_TRUE(detection.has_corners);
  EXPECT_FLOAT_EQ(detection.confidence, 0.9F);
  EXPECT_FLOAT_EQ(detection.quad_confidence, 0.8F);
  EXPECT_EQ(detection.color_id, 1);
  EXPECT_EQ(detection.num_id, 3);
  EXPECT_EQ(detection.label, "blue3");
  EXPECT_DOUBLE_EQ(ready->frame.detector_timings.detector_total_ms, 14.5);
  EXPECT_DOUBLE_EQ(ready->frame.detector_timings.detector_pre_ms, 1.5);
  EXPECT_DOUBLE_EQ(ready->frame.detector_timings.detector_forward_ms, 11.0);
  EXPECT_DOUBLE_EQ(ready->frame.detector_timings.detector_post_ms, 2.0);
  EXPECT_EQ(ready->pose.pose_epoch, 7);
  EXPECT_EQ(ready->pose.clock_generation, 2u);
  EXPECT_EQ(ready->pose.vision_time_us, 1000000u);
  EXPECT_DOUBLE_EQ(ready->pose.yaw_rad, 0.25);
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(calls, 2);

  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1026000), [&](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Consumed observation was queried again";
      return std::nullopt;
    }));
}

// Catches an unbounded queue or dropping the newest source when capacity is exceeded.
TEST(V3FramePipeline, FifthInsertionDropsOldestBeforeLookup)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  pipeline.enqueue(frame_at(11, 1001000));
  pipeline.enqueue(frame_at(12, 1002000));
  pipeline.enqueue(frame_at(13, 1003000));
  pipeline.enqueue(frame_at(14, 1004000));
  ASSERT_EQ(pipeline.pending_size(), 4u);
  EXPECT_EQ(pipeline.counters().dropped_overflow, 1u);

  std::vector<std::uint32_t> queries;
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1015000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      return std::nullopt;
    }));
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{1004000u, 1003000u, 1002000u, 1001000u}));
  EXPECT_EQ(pipeline.pending_size(), 4u);
}

// Catches using a rounded/wrapped age, accepting future times, or an inclusive
// 200 ms limit (the budget covers the frame_exposure_lag_ms rollback).
TEST(V3FramePipeline, SourceAgeUsesFullTimeAndStrictBoundary)
{
  struct Case { const char * name; std::int64_t now_us; bool ready; };
  const Case cases[] = {
    {"just_inside", 1399999, true},
    {"exactly_limit", 1400000, false},
    {"past_limit", 1400001, false},
    {"future_source", 999999, false},
  };
  for (const auto & test : cases) {
    SCOPED_TRACE(test.name);
    V3FramePipeline pipeline;
    pipeline.enqueue(frame_at(10, 1000000));
    int calls = 0;
    const auto result = pipeline.take_latest_ready(
      context_at(test.now_us), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
        ++calls;
        EXPECT_EQ(query, 1000000u);
        return pose_for(1000000u, at_us(test.now_us - 1000));
      });
    EXPECT_EQ(result.has_value(), test.ready);
    EXPECT_EQ(calls, test.ready ? 1 : 0);
    EXPECT_EQ(pipeline.pending_size(), 0u);
    EXPECT_EQ(pipeline.counters().dropped_expired, test.ready ? 0u : 1u);
  }
}

// Catches treating the missing timestamp sentinel as a usable image (or subtracting it).
TEST(V3FramePipeline, MissingSourceTimestampIsDiscardedWithoutLookup)
{
  V3FramePipeline pipeline;
  auto frame = frame_at(10, 1000000);
  frame.timestamp = Clock::time_point::min();
  pipeline.enqueue(std::move(frame));
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1015000), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Missing source time must not be looked up";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_expired, 1u);
}

// Catches confusing a genuine zero source time/query with a missing timestamp sentinel.
TEST(V3FramePipeline, ClockOriginTimestampIsUsable)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 0));
  const auto ready = pipeline.take_latest_ready(
    context_at(15000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 0u);
      return pose_for(0u, at_us(14000));
    });
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready->frame.timestamp, at_us(0));
  EXPECT_EQ(ready->pose.vision_time_us, 0u);
}

// Catches querying/consuming observations when no fresh valid state authorizes the frame.
TEST(V3FramePipeline, InvalidStateDefersUntilFreshValidStateArrives)
{
  struct Case {
    const char * name;
    std::function<void(V3FrameContext &)> invalidate;
  };
  const Case cases[] = {
    {"absent", [](auto & context) { context.state.reset(); }},
    {"attitude_flag", [](auto & context) { context.state->state.attitude_valid = false; }},
    {"stale", [](auto & context) { context.state->received_at = at_us(964999); }},
    {"future_receipt", [](auto & context) { context.state->received_at = at_us(1015001); }},
    {"missing_receipt", [](auto & context) { context.state->received_at = Clock::time_point::min(); }},
    {"ancient_receipt", [](auto & context) {
      context.state->received_at = Clock::time_point::min() + 1ms;
    }},
    {"negative_timeout", [](auto & context) { context.state_timeout = -1ms; }},
    {"nan_attitude", [](auto & context) {
      context.state->state.attitude.w() = std::numeric_limits<double>::quiet_NaN();
    }},
    {"zero_attitude", [](auto & context) { context.state->state.attitude.coeffs().setZero(); }},
    {"nonunit_attitude", [](auto & context) { context.state->state.attitude.w() = 1.01; }},
    {"invalid_raw_norm", [](auto & context) { context.state->state.raw_attitude_norm = 1.01; }},
  };
  for (const auto & test : cases) {
    SCOPED_TRACE(test.name);
    V3FramePipeline pipeline;
    pipeline.enqueue(frame_at(10, 1000000));
    auto context = context_at(1015000);
    test.invalidate(context);
    int calls = 0;
    const auto blocked = pipeline.take_latest_ready(
      context, [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
        ++calls;
        EXPECT_EQ(query, 1000000u);
        return pose_for(1000000u, at_us(1014000));
      });
    EXPECT_FALSE(blocked);
    EXPECT_EQ(calls, 0);
    EXPECT_EQ(pipeline.pending_size(), 1u);
    const auto ready = pipeline.take_latest_ready(
      context_at(1025000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
        EXPECT_EQ(query, 1000000u);
        return pose_for(1000000u, at_us(1024000));
      });
    ASSERT_TRUE(ready);
    EXPECT_EQ(ready->frame.frame_id, 10u);
  }
}

// Catches returning early on absent state before pruning expired pending images.
TEST(V3FramePipeline, UnavailableStateCannotRetainExpiredFrames)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  auto context = context_at(1400000);
  context.state.reset();
  EXPECT_FALSE(pipeline.take_latest_ready(
    context, [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Expired frame queried with absent state";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_expired, 1u);
}

// Catches ignoring a caller's state timeout or using < where freshness allows equality.
TEST(V3FramePipeline, StateFreshnessUsesConfiguredTimeoutIncludingBoundary)
{
  for (const bool within_timeout : {true, false}) {
    SCOPED_TRACE(within_timeout);
    V3FramePipeline pipeline;
    pipeline.enqueue(frame_at(10, 1000000));
    auto context = context_at(1015000);
    context.state_timeout = 3ms;
    context.state->received_at = at_us(within_timeout ? 1012000 : 1011999);
    int calls = 0;
    const auto ready = pipeline.take_latest_ready(
      context, [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
        ++calls;
        EXPECT_EQ(query, 1000000u);
        return pose_for(1000000u, at_us(1014000));
      });
    EXPECT_EQ(ready.has_value(), within_timeout);
    EXPECT_EQ(calls, within_timeout ? 1 : 0);
    EXPECT_EQ(pipeline.pending_size(), within_timeout ? 0u : 1u);
  }
}

// Catches substituting a made-up epoch for an observation admitted without EC state evidence.
TEST(V3FramePipeline, MissingSourceEpochIsDiscardedWithoutLookup)
{
  V3FramePipeline pipeline;
  auto frame = frame_at(10, 1000000);
  frame.pose_epoch.reset();
  pipeline.enqueue(std::move(frame));
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1015000), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Observation without epoch evidence queried";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_epoch, 1u);
}

// Catches conflating epoch 0 with absence, including after uint16 epoch rollover.
TEST(V3FramePipeline, RealEpochZeroIsAcceptedAfterEpochRollover)
{
  V3FramePipeline pipeline;
  auto old = frame_at(10, 1000000);
  old.pose_epoch = 65535;
  pipeline.enqueue(std::move(old));
  auto current = frame_at(11, 1001000);
  current.pose_epoch = 0;
  pipeline.enqueue(std::move(current));
  auto context = context_at(1015000);
  context.state->state.pose_epoch = 0;
  const auto ready = pipeline.take_latest_ready(
    context, [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1001000u);
      auto pose = pose_for(1001000u, at_us(1014000));
      pose.pose_epoch = 0;
      return pose;
    });
  ASSERT_TRUE(ready);
  ASSERT_TRUE(ready->frame.pose_epoch);
  EXPECT_EQ(*ready->frame.pose_epoch, 0);
  EXPECT_EQ(ready->pose.pose_epoch, 0);
  EXPECT_EQ(ready->frame.frame_id, 11u);
  EXPECT_EQ(pipeline.counters().dropped_epoch, 1u);
  EXPECT_EQ(pipeline.counters().dropped_superseded, 0u);
}

// Catches retaining images across incompatible clock generations or treating generation 0 as missing.
TEST(V3FramePipeline, GenerationChangesPruneAllIncompatibleFrames)
{
  V3FramePipeline pipeline;
  auto oldest = frame_at(10, 1000000);
  oldest.clock_generation = 0;
  pipeline.enqueue(std::move(oldest));
  pipeline.enqueue(frame_at(11, 1001000));
  auto current = frame_at(12, 1002000);
  current.clock_generation = 3;
  pipeline.enqueue(std::move(current));
  auto context = context_at(1015000);
  context.clock_generation = 3;
  const auto ready = pipeline.take_latest_ready(
    context, [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1002000u);
      auto pose = pose_for(1002000u, at_us(1014000));
      pose.clock_generation = 3;
      return pose;
    });
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready->frame.frame_id, 12u);
  EXPECT_EQ(pipeline.counters().dropped_generation, 2u);
  auto next = frame_at(13, 1016000);
  next.clock_generation = 3;
  pipeline.enqueue(std::move(next));
  context = context_at(1025000);
  context.clock_generation = 4;
  EXPECT_FALSE(pipeline.take_latest_ready(
    context, [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Old generation queried";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_generation, 3u);
}

// A sync gap must not throw away the image. Interpolation can fail; the held pose still needs it.
TEST(V3FramePipeline, InvalidClockSyncKeepsPendingUntilHeldPoseConsumesIt)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  pipeline.enqueue(frame_at(11, 1001000));
  auto context = context_at(1015000);
  context.clock_sync_valid = false;
  EXPECT_FALSE(pipeline.take_latest_ready(
    context, [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 2u);
  const auto held = pipeline.take_latest_held(context);
  ASSERT_TRUE(held.has_value());
  EXPECT_EQ(held->frame_id, 11u);
  EXPECT_EQ(pipeline.pending_size(), 0u);
}

// Catches pruning only the chosen frame while leaving an authoritative old epoch in the queue.
TEST(V3FramePipeline, AuthoritativeEpochChangePrunesEvenIfNoPoseIsReady)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  auto current = frame_at(11, 1001000);
  current.pose_epoch = 8;
  pipeline.enqueue(std::move(current));
  auto context = context_at(1015000);
  context.state->state.pose_epoch = 8;
  std::vector<std::uint32_t> queries;
  EXPECT_FALSE(pipeline.take_latest_ready(
    context, [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      return std::nullopt;
    }));
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{1001000u}));
  EXPECT_EQ(pipeline.pending_size(), 1u);
  EXPECT_EQ(pipeline.counters().dropped_epoch, 1u);
}

// Catches trusting a returned pose without checking its source query, coordinate system or usability.
TEST(V3FramePipeline, UnusablePoseCannotConsumeItsObservation)
{
  struct Case {
    const char * name;
    std::function<void(GimbalV3Pose &)> invalidate;
  };
  const Case cases[] = {
    {"wrong_query", [](auto & pose) { pose.vision_time_us = 1000001u; }},
    {"wrong_epoch", [](auto & pose) { pose.pose_epoch = 8; }},
    {"wrong_generation", [](auto & pose) { pose.clock_generation = 3; }},
    {"nan_attitude", [](auto & pose) { pose.attitude.x() = std::numeric_limits<double>::quiet_NaN(); }},
    {"zero_attitude", [](auto & pose) { pose.attitude.coeffs().setZero(); }},
    {"nonunit_attitude", [](auto & pose) { pose.attitude.w() = 1.01; }},
    {"nan_yaw", [](auto & pose) { pose.yaw_rad = std::numeric_limits<double>::quiet_NaN(); }},
    {"infinite_pitch", [](auto & pose) { pose.pitch_down_rad = std::numeric_limits<double>::infinity(); }},
    {"infinite_yaw_rate", [](auto & pose) { pose.yaw_rate_rad_s = std::numeric_limits<double>::infinity(); }},
    {"nan_pitch_rate", [](auto & pose) { pose.pitch_down_rate_rad_s = std::numeric_limits<double>::quiet_NaN(); }},
    {"missing_receipt", [](auto & pose) { pose.received_at = Clock::time_point::min(); }},
    {"ancient_receipt", [](auto & pose) { pose.received_at = Clock::time_point::min() + 1ms; }},
    {"future_receipt", [](auto & pose) { pose.received_at = at_us(1015001); }},
    {"stale_receipt", [](auto & pose) { pose.received_at = at_us(564999); }},
  };
  for (const auto & test : cases) {
    SCOPED_TRACE(test.name);
    V3FramePipeline pipeline;
    pipeline.enqueue(frame_at(10, 1000000));
    int calls = 0;
    const auto blocked = pipeline.take_latest_ready(
      context_at(1015000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
        ++calls;
        EXPECT_EQ(query, 1000000u);
        auto pose = pose_for(1000000u, at_us(1014000));
        test.invalidate(pose);
        return pose;
      });
    EXPECT_FALSE(blocked);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(pipeline.pending_size(), 1u);
    const auto ready = pipeline.take_latest_ready(
      context_at(1025000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
        EXPECT_EQ(query, 1000000u);
        return pose_for(1000000u, at_us(1024000));
      });
    ASSERT_TRUE(ready);
    EXPECT_EQ(ready->frame.frame_id, 10u);
  }
}

// Catches consuming the first/oldest ready frame, or losing a newer frame awaiting its bracket.
TEST(V3FramePipeline, LatestReadyDropsOlderFramesAndPreservesNewerUnready)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  pipeline.enqueue(frame_at(11, 1010000));
  pipeline.enqueue(frame_at(12, 1020000));
  pipeline.enqueue(frame_at(13, 1030000));
  std::vector<std::uint32_t> queries;
  const auto ready = pipeline.take_latest_ready(
    context_at(1040000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      if (query == 1030000u) return std::nullopt;
      EXPECT_EQ(query, 1020000u);
      return pose_for(1020000u, at_us(1039000));
    });
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready->frame.frame_id, 12u);
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{1030000u, 1020000u}));
  EXPECT_EQ(pipeline.pending_size(), 1u);
  EXPECT_EQ(pipeline.counters().dropped_superseded, 2u);
  const auto later = pipeline.take_latest_ready(
    context_at(1041000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1030000u);
      return pose_for(1030000u, at_us(1040000));
    });
  ASSERT_TRUE(later);
  EXPECT_EQ(later->frame.frame_id, 13u);
  EXPECT_EQ(pipeline.pending_size(), 0u);
}

// Catches repeated polling of an unready candidate instead of exactly one lookup per retained image.
TEST(V3FramePipeline, EachUnreadyCandidateIsQueriedOnlyOncePerSelection)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  pipeline.enqueue(frame_at(11, 1010000));
  pipeline.enqueue(frame_at(12, 1020000));
  pipeline.enqueue(frame_at(13, 1030000));
  std::vector<std::uint32_t> queries;
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1040000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      return std::nullopt;
    }));
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{1030000u, 1020000u, 1010000u, 1000000u}));
  EXPECT_EQ(pipeline.pending_size(), 4u);
}

// Catches treating insertion order as source-time order and dropping a newer unready image.
TEST(V3FramePipeline, OutOfOrderAdmissionStillSelectsLatestSourceTime)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(12, 1020000));
  pipeline.enqueue(frame_at(10, 1000000));
  pipeline.enqueue(frame_at(13, 1030000));
  std::vector<std::uint32_t> queries;
  const auto ready = pipeline.take_latest_ready(
    context_at(1040000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      if (query == 1030000u) return std::nullopt;
      EXPECT_EQ(query, 1020000u);
      return pose_for(1020000u, at_us(1039000));
    });
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready->frame.frame_id, 12u);
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{1030000u, 1020000u}));
  EXPECT_EQ(pipeline.pending_size(), 1u);
  EXPECT_EQ(pipeline.counters().dropped_superseded, 1u);
}

// Catches accepting older/equal source timestamps after a newer observation was consumed.
TEST(V3FramePipeline, SourceTimeMustIncreaseAcrossSelections)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(12, 1020000));
  ASSERT_TRUE(pipeline.take_latest_ready(
    context_at(1025000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1020000u);
      return pose_for(1020000u, at_us(1024000));
    }));
  pipeline.enqueue(frame_at(11, 1019000));
  pipeline.enqueue(frame_at(12, 1020000));
  pipeline.enqueue(frame_at(13, 1021000));
  std::vector<std::uint32_t> queries;
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1030000), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      return std::nullopt;
    }));
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{1021000u}));
  EXPECT_EQ(pipeline.pending_size(), 1u);
  EXPECT_EQ(pipeline.counters().dropped_superseded, 2u);
}

// Catches consuming two copies of one source time even when their frame IDs differ.
TEST(V3FramePipeline, EqualSourceTimestampsAreConsumedOnce)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  pipeline.enqueue(frame_at(11, 1000000));
  const auto ready = pipeline.take_latest_ready(
    context_at(1015000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1000000u);
      return pose_for(1000000u, at_us(1014000));
    });
  ASSERT_TRUE(ready);
  EXPECT_EQ(ready->frame.frame_id, 11u);
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_superseded, 1u);
  pipeline.enqueue(frame_at(12, 1000000));
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1025000), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Equal source timestamp was queried again";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.counters().dropped_superseded, 2u);
}

// Catches using uint32 query order/age to select frames when the microsecond clock wraps.
TEST(V3FramePipeline, QueryWrapPreservesFullTimestampOrder)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 4294967280LL));  // 2^32 - 16: query 0xfffffff0.
  pipeline.enqueue(frame_at(11, 4294967312LL));  // 2^32 + 16: query 16.
  std::vector<std::uint32_t> queries;
  const auto first = pipeline.take_latest_ready(
    context_at(4294980000LL), [&](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      queries.push_back(query);
      if (query == 16u) return std::nullopt;
      EXPECT_EQ(query, 0xfffffff0u);
      return pose_for(0xfffffff0u, at_us(4294979000LL));
    });
  ASSERT_TRUE(first);
  EXPECT_EQ(first->frame.frame_id, 10u);
  EXPECT_EQ(queries, (std::vector<std::uint32_t>{16u, 0xfffffff0u}));
  EXPECT_EQ(pipeline.pending_size(), 1u);
  const auto second = pipeline.take_latest_ready(
    context_at(4294981000LL), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 16u);
      return pose_for(16u, at_us(4294980000LL));
    });
  ASSERT_TRUE(second);
  EXPECT_EQ(second->frame.frame_id, 11u);
  EXPECT_GT(second->frame.timestamp, first->frame.timestamp);
}

// Catches a wrapped query making an expired image appear recent.
TEST(V3FramePipeline, SourceExpiryAcrossQueryWrapStillUsesFullTimestamp)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 4294950000LL));
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(4295350000LL), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Source aged 400 ms queried across wrap";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_expired, 1u);
}

// Catches clearing the consumed-time watermark/cumulative audit or leaving pending data behind.
TEST(V3FramePipeline, ClearDiscardsPendingButKeepsConsumptionAndDropHistory)
{
  V3FramePipeline pipeline;
  pipeline.enqueue(frame_at(10, 1000000));
  ASSERT_TRUE(pipeline.take_latest_ready(
    context_at(1010000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1000000u);
      return pose_for(1000000u, at_us(1009000));
    }));
  pipeline.enqueue(frame_at(11, 1001000));
  pipeline.enqueue(frame_at(12, 1002000));
  pipeline.enqueue(frame_at(13, 1003000));
  pipeline.enqueue(frame_at(14, 1004000));
  pipeline.enqueue(frame_at(15, 1005000));
  EXPECT_EQ(pipeline.counters().dropped_overflow, 1u);
  pipeline.clear();
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_overflow, 1u);
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1025000), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Cleared observation queried";
      return std::nullopt;
    }));
  pipeline.enqueue(frame_at(16, 1000000));
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1025000), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Consumed observation replayed after clear";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.counters().dropped_superseded, 1u);
}

// Catches discarding a matched no-target image, which must drive normal tracking target loss.
TEST(V3FramePipeline, ValidPoseWithEmptyDetectionsIsStillConsumed)
{
  V3FramePipeline pipeline;
  auto frame = frame_at(10, 1000000);
  frame.detections.clear();
  pipeline.enqueue(std::move(frame));
  const auto ready = pipeline.take_latest_ready(
    context_at(1015000), [](const std::uint32_t query) -> std::optional<GimbalV3Pose> {
      EXPECT_EQ(query, 1000000u);
      return pose_for(1000000u, at_us(1014000));
    });
  ASSERT_TRUE(ready);
  EXPECT_TRUE(ready->frame.detections.empty());
  EXPECT_EQ(ready->frame.frame_id, 10u);
  EXPECT_EQ(pipeline.pending_size(), 0u);
}

// Catches signed duration overflow making an ancient full-clock source appear unexpired.
TEST(V3FramePipeline, AncientSourceCannotBecomeRecentThroughDurationOverflow)
{
  V3FramePipeline pipeline;
  auto frame = frame_at(10, 1000000);
  frame.timestamp = Clock::time_point::min() + 1ms;
  pipeline.enqueue(std::move(frame));
  EXPECT_FALSE(pipeline.take_latest_ready(
    context_at(1015000), [](const std::uint32_t) -> std::optional<GimbalV3Pose> {
      ADD_FAILURE() << "Ancient source queried after duration overflow";
      return std::nullopt;
    }));
  EXPECT_EQ(pipeline.pending_size(), 0u);
  EXPECT_EQ(pipeline.counters().dropped_expired, 1u);
}
