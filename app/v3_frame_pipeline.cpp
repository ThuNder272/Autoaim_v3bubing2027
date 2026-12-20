#include "app/v3_frame_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace sf2::app
{
namespace
{

constexpr std::size_t kPendingCapacity = 4;
// Frame timestamps are rolled back by camera.frame_exposure_lag_ms (~100ms
// bench) toward the exposure instant, so a fresh frame legitimately appears
// that old on arrival; this budget must exceed the rollback plus processing
// or every frame is dropped as expired (03:58 bench: 9449 frames all lost
// while 2787 carried detections).
constexpr auto kMaximumSourceAge = std::chrono::milliseconds(400);
// Match the V3-lite link's accepted raw quaternion norm; never repair a bad pose here.
constexpr double kQuaternionNormTolerance = 0.001;

bool unit_attitude(const Eigen::Quaterniond & attitude)
{
  return attitude.coeffs().allFinite() &&
         std::abs(attitude.norm() - 1.0) <= kQuaternionNormTolerance;
}

bool fresh_receipt(
  const std::chrono::steady_clock::time_point received_at,
  const V3FrameContext & context, const std::chrono::milliseconds max_age)
{
  if (received_at == std::chrono::steady_clock::time_point::min() ||
      max_age < std::chrono::milliseconds::zero() || context.now < received_at)
  {
    return false;
  }
  // Compare against the age cutoff: subtracting a very old receipt can overflow.
  return context.now < std::chrono::steady_clock::time_point::min() + max_age ||
         received_at >= context.now - max_age;
}

bool usable_state(const V3FrameContext & context)
{
  if (!context.state || !fresh_receipt(context.state->received_at, context, context.state_timeout))
  {
    return false;
  }
  const auto & state = context.state->state;
  return state.attitude_valid && unit_attitude(state.attitude) &&
         std::isfinite(state.raw_attitude_norm) &&
         std::abs(state.raw_attitude_norm - 1.0) <= kQuaternionNormTolerance &&
         std::isfinite(state.yaw_rad) && std::isfinite(state.pitch_down_rad) &&
         std::isfinite(state.yaw_rate_rad_s) && std::isfinite(state.pitch_down_rate_rad_s);
}

bool usable_pose(
  const io::GimbalV3Pose & pose, const std::uint32_t query,
  const V3PendingFrame & frame, const V3FrameContext & context)
{
  return pose.vision_time_us == query && pose.pose_epoch == *frame.pose_epoch &&
         pose.clock_generation == context.clock_generation &&
         // 配帧姿态接收时刻天然老于回拨量(frame_exposure_lag_ms):查询时刻在
         // 100ms 前,插值取的 after 样本 received_at 距 now ≈ lag。时效窗必须
         // 覆盖回拨+插值跨度,否则回拨后配帧永远失败(20:58 台架:POSE_GRACE
         // 11741 帧,串口/检测全正常)。最新 STATE 的新鲜度仍用 state_timeout。
         unit_attitude(pose.attitude) &&
         fresh_receipt(
           pose.received_at, context, context.state_timeout + kMaximumSourceAge) &&
         std::isfinite(pose.yaw_rad) && std::isfinite(pose.pitch_down_rad) &&
         std::isfinite(pose.yaw_rate_rad_s) && std::isfinite(pose.pitch_down_rate_rad_s);
}

}  // namespace

void V3FramePipeline::enqueue(V3PendingFrame frame)
{
  if (frame.timestamp == std::chrono::steady_clock::time_point::min()) {
    ++counters_.dropped_expired;
    return;
  }
  if (!frame.pose_epoch) {
    ++counters_.dropped_epoch;
    return;
  }
  if (last_consumed_timestamp_ && frame.timestamp <= *last_consumed_timestamp_) {
    ++counters_.dropped_superseded;
    return;
  }
  // cv::Mat copies alias storage; display overlays must not mutate pending evidence.
  frame.image = frame.image.clone();
  const auto position = std::upper_bound(
    pending_.begin(), pending_.end(), frame.timestamp,
    [](const auto timestamp, const V3PendingFrame & pending) {
      return timestamp < pending.timestamp;
    });
  pending_.insert(position, std::move(frame));
  if (pending_.size() > kPendingCapacity) {
    pending_.pop_front();
    ++counters_.dropped_overflow;
  }
}

std::optional<V3MatchedFrame> V3FramePipeline::take_latest_ready(
  const V3FrameContext & context, const PoseLookup & lookup)
{
  const bool state_usable = usable_state(context);
  for (auto frame = pending_.begin(); frame != pending_.end();) {
    if (context.now < frame->timestamp ||
      (context.now >= std::chrono::steady_clock::time_point::min() + kMaximumSourceAge &&
      frame->timestamp <= context.now - kMaximumSourceAge))
    {
      ++counters_.dropped_expired;
    } else if (frame->clock_generation != context.clock_generation) {
      ++counters_.dropped_generation;
    } else if (!frame->pose_epoch ||
      (state_usable && *frame->pose_epoch != context.state->state.pose_epoch))
    {
      ++counters_.dropped_epoch;
    } else if (last_consumed_timestamp_ && frame->timestamp <= *last_consumed_timestamp_) {
      ++counters_.dropped_superseded;
    } else {
      ++frame;
      continue;
    }
    frame = pending_.erase(frame);
  }

  if (!state_usable) return std::nullopt;
  for (auto frame = pending_.rbegin(); frame != pending_.rend(); ++frame) {
    const auto query = static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
        frame->timestamp.time_since_epoch()).count());
    auto pose = lookup(query);
    if (!pose || !usable_pose(*pose, query, *frame, context)) continue;
    pose->interpolated = true;

    last_consumed_timestamp_ = frame->timestamp;
    V3MatchedFrame result{std::move(*frame), *pose};
    // Equal source times are the same observation too; never replay a duplicate.
    const auto end = std::upper_bound(
      pending_.begin(), pending_.end(), *last_consumed_timestamp_,
      [](const auto timestamp, const V3PendingFrame & pending) {
        return timestamp < pending.timestamp;
      });
    counters_.dropped_superseded += static_cast<std::uint64_t>(
      std::distance(pending_.begin(), end) - 1);
    pending_.erase(pending_.begin(), end);
    return result;
  }
  return std::nullopt;
}

std::optional<V3PendingFrame> V3FramePipeline::take_latest_held(const V3FrameContext & context)
{
  const bool state_usable = usable_state(context);
  for (auto frame = pending_.begin(); frame != pending_.end();) {
    if (context.now < frame->timestamp ||
      (context.now >= std::chrono::steady_clock::time_point::min() + kMaximumSourceAge &&
      frame->timestamp <= context.now - kMaximumSourceAge))
    {
      ++counters_.dropped_expired;
    } else if (frame->clock_generation != context.clock_generation) {
      ++counters_.dropped_generation;
    } else if (!frame->pose_epoch ||
      (state_usable && *frame->pose_epoch != context.state->state.pose_epoch))
    {
      ++counters_.dropped_epoch;
    } else if (last_consumed_timestamp_ && frame->timestamp <= *last_consumed_timestamp_) {
      ++counters_.dropped_superseded;
    } else {
      ++frame;
      continue;
    }
    frame = pending_.erase(frame);
  }
  if (!state_usable || pending_.empty()) return std::nullopt;

  auto chosen = std::prev(pending_.end());
  last_consumed_timestamp_ = chosen->timestamp;
  V3PendingFrame result = std::move(*chosen);
  counters_.dropped_superseded += static_cast<std::uint64_t>(pending_.size() - 1);
  pending_.clear();
  return result;
}

void V3FramePipeline::clear()
{
  pending_.clear();
}

std::size_t V3FramePipeline::pending_size() const
{
  return pending_.size();
}

const V3FramePipelineCounters & V3FramePipeline::counters() const
{
  return counters_;
}

}  // namespace sf2::app
