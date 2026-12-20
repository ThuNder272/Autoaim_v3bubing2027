#include "app/v3_tracking_session.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <utility>

namespace sf2::app
{
namespace
{
bool unit_attitude(const Eigen::Quaterniond & attitude)
{
  return attitude.coeffs().allFinite() && std::abs(attitude.norm() - 1.0) <= 0.001;
}
// 配帧结果年龄预算:帧时间戳按 camera.frame_exposure_lag_ms(台架 ~100ms)
// 回拨到曝光时刻,配帧成功的帧与其姿态到达时天然已有该年龄。预算须覆盖
// 回拨+处理,与 v3_frame_pipeline 的 kMaximumSourceAge 同语义;否则回拨后
// current() 的 50ms 窗永远拒绝配帧结果(21:02 台架:同步/STATE/检测/发送
// 全正常,POSE_GRACE 全程,预测框消失)。
constexpr auto kMatchedAgeBudget = std::chrono::milliseconds(450);
bool fresh(
  std::chrono::steady_clock::time_point time, const V3FrameContext & context,
  const std::chrono::milliseconds max_age)
{
  return time != std::chrono::steady_clock::time_point::min() &&
    max_age >= std::chrono::milliseconds::zero() && time <= context.now &&
    (context.now < std::chrono::steady_clock::time_point::min() + max_age ||
     time >= context.now - max_age);
}
}

bool V3TrackingSession::usable_state(const V3FrameContext & context)
{
  if (!context.state || !fresh(context.state->received_at, context, context.state_timeout))
  {
    return false;
  }
  const auto & state = context.state->state;
  return state.attitude_valid && unit_attitude(state.attitude) &&
    std::isfinite(state.raw_attitude_norm) && std::abs(state.raw_attitude_norm - 1.0) <= 0.001 &&
    std::isfinite(state.yaw_rad) && std::isfinite(state.pitch_down_rad) &&
    std::isfinite(state.yaw_rate_rad_s) && std::isfinite(state.pitch_down_rate_rad_s);
}

bool V3TrackingSession::observe(const V3FrameContext & context)
{
  const bool generation_changed = generation_ && *generation_ != context.clock_generation;
  const bool known_epoch = usable_state(context);
  const bool epoch_changed = known_epoch && epoch_ && *epoch_ != context.state->state.pose_epoch;
  generation_ = context.clock_generation;
  if (known_epoch) {
    // The existing context setter owns the one epoch reset.
    if (!epoch_ || epoch_changed) {
      bridge_.set_absolute_reference_context(context.state->state.pose_epoch, 0, false, false);
    }
    epoch_ = context.state->state.pose_epoch;
  }
  if (epoch_changed) ++epoch_resets_;
  if (generation_changed && !epoch_changed) bridge_.reset_tracking();
  if (generation_changed || epoch_changed) last_matched_time_.reset();
  if (generation_changed || epoch_changed) pipeline_.clear();
  return generation_changed || epoch_changed;
}

void V3TrackingSession::enqueue(V3PendingFrame frame, const V3FrameContext & context)
{
  observe(context);
  if (!usable_state(context) ||
      frame.clock_generation != context.clock_generation || !frame.pose_epoch ||
      *frame.pose_epoch != context.state->state.pose_epoch) return;
  pipeline_.enqueue(std::move(frame));
}

bool V3TrackingSession::current(const V3MatchedFrame & source, const V3FrameContext & context) const
{
  return usable_state(context) &&
    source.frame.clock_generation == context.clock_generation &&
    source.pose.clock_generation == context.clock_generation &&
    source.frame.pose_epoch && *source.frame.pose_epoch == context.state->state.pose_epoch &&
    source.pose.pose_epoch == context.state->state.pose_epoch &&
    source.frame.timestamp <= context.now &&
    context.now - source.frame.timestamp < kMatchedAgeBudget &&
    fresh(source.pose.received_at, context, kMatchedAgeBudget);
}
V3TrackingUpdate V3TrackingSession::process(
  const V3FrameContext & context, const V3FramePipeline::PoseLookup & lookup,
  const std::function<V3FrameContext()> & recheck,
  const std::function<std::optional<std::uint32_t>(std::uint32_t)> & ec_time,
  double bullet_speed, bool catch_up_to_wall_clock)
{
  observe(context);
  V3TrackingUpdate update;
  update.track.aim_block_reason = "v3_pose_pending";
  auto selected = pipeline_.take_latest_ready(context, lookup);
  bool held_pose = false;
  if (!selected && usable_state(context)) {
    if (auto frame = pipeline_.take_latest_held(context)) {
      const auto query = static_cast<std::uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
          frame->timestamp.time_since_epoch()).count());
      io::GimbalV3Pose pose;
      pose.pose_epoch = context.state->state.pose_epoch;
      pose.vision_time_us = query;
      pose.interpolated = false;
      pose.attitude = context.state->state.attitude;
      pose.yaw_rad = context.state->state.yaw_rad;
      pose.pitch_down_rad = context.state->state.pitch_down_rad;
      pose.yaw_rate_rad_s = context.state->state.yaw_rate_rad_s;
      pose.pitch_down_rate_rad_s = context.state->state.pitch_down_rate_rad_s;
      pose.received_at = context.state->received_at;
      pose.clock_generation = context.clock_generation;
      selected = V3MatchedFrame{std::move(*frame), pose};
      held_pose = true;
    }
  }
  if (!selected) return update;
  const auto reference_time = ec_time(selected->pose.vision_time_us);
  const auto latest = recheck();
  observe(latest);
  const bool time_aligned = !held_pose && reference_time.has_value() && latest.clock_sync_valid &&
    selected->pose.interpolated;
  if (!current(*selected, latest) || (held_pose && !usable_state(latest))) {
    update.track.aim_block_reason = "v3_pose_unavailable";
    return update;
  }
  if (!held_pose && !time_aligned) {
    update.track.aim_block_reason = "v3_pose_unavailable";
    return update;
  }
  if (last_matched_time_ && latest.now - *last_matched_time_ >= std::chrono::milliseconds(150)) {
    bridge_.reset_tracking();
    ++gap_resets_;
  }
  const auto & source = *selected;
  // C 板四元数按绕 +Y 正转为抬头约定（见 gimbal_v3_lite_link.cpp:283），
  // 而右手 NWU 系（X前 Y左 Z上）绕 +Y 正转为低头；传入 Solver 前按
  // Rz(yaw) * Ry(pitch_down) * Rx(roll) 重建以对齐右手系俯仰方向。
  const auto & q = source.pose.attitude;
  const double roll_rad = std::atan2(
    2.0 * (q.w() * q.x() + q.y() * q.z()),
    1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()));
  const Eigen::Quaterniond solver_attitude(
    Eigen::AngleAxisd(source.pose.yaw_rad, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(source.pose.pitch_down_rad, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX()));
  bridge_.set_gimbal_quaternion(solver_attitude);
  bridge_.set_command_euler_deg(source.pose.yaw_rad * 180.0 / std::numbers::pi,
    -source.pose.pitch_down_rad * 180.0 / std::numbers::pi);
  bridge_.set_absolute_reference_context(
    source.pose.pose_epoch, reference_time.value_or(0), false, time_aligned);
  if (latest.state->state.bullet_speed_m_s > 0) bullet_speed = latest.state->state.bullet_speed_m_s;
  update.track = bridge_.process_frame(source.frame.image, source.frame.detections,
    source.frame.timestamp, bullet_speed, catch_up_to_wall_clock);
  last_matched_time_ = latest.now;
  update.source = std::move(selected);
  return update;
}
}  // namespace sf2::app
