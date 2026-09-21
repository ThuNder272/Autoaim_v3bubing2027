#include "app/yaw_continuity.hpp"

#include <algorithm>
#include <cmath>

namespace sf2
{
namespace app
{

namespace
{
constexpr double kRateEmaAlpha = 0.3;
}

YawContinuityMonitor::YawContinuityMonitor(
  double window_s, double stall_dps, double cmd_on_deg, double target_moving_rad_s)
: window_s_(std::max(0.5, window_s)),
  stall_dps_(stall_dps),
  cmd_on_deg_(cmd_on_deg),
  target_moving_rad_s_(target_moving_rad_s)
{
}

void YawContinuityMonitor::push(
  std::chrono::steady_clock::time_point timestamp, double feedback_yaw_deg, double cmd_yaw_deg,
  double target_omega_rad_s, bool has_target)
{
  if (has_prev_) {
    const double dt = std::chrono::duration<double>(timestamp - prev_timestamp_).count();
    // 丢帧/时间倒退时重建速度估计,避免假跳变计入窗口
    if (dt > 1e-4 && dt < 0.2) {
      const double rate_raw = (feedback_yaw_deg - prev_yaw_deg_) / dt;
      rate_ema_dps_ += kRateEmaAlpha * (rate_raw - rate_ema_dps_);
    }
  } else {
    rate_ema_dps_ = 0.0;
  }
  has_prev_ = true;
  prev_yaw_deg_ = feedback_yaw_deg;
  prev_timestamp_ = timestamp;

  const double t_seconds =
    std::chrono::duration<double>(timestamp.time_since_epoch()).count();
  YawContinuitySample sample;
  sample.t_seconds = t_seconds;
  sample.rate_smooth_dps = rate_ema_dps_;
  sample.target_moving = has_target && std::abs(target_omega_rad_s) > target_moving_rad_s_;
  sample.cmd_on = std::abs(cmd_yaw_deg) >= cmd_on_deg_;
  window_.push_back(sample);
  while (
    window_.size() > 2 && window_.back().t_seconds - window_.front().t_seconds > window_s_) {
    window_.pop_front();
  }
}

YawContinuityStats YawContinuityMonitor::stats() const
{
  YawContinuityStats out;
  if (window_.size() < 10) {
    return out;
  }
  out.valid = true;
  out.rate_smooth_dps = window_.back().rate_smooth_dps;

  int target_moving_frames = 0;
  int stalled_while_moving = 0;
  int cmd_on_frames = 0;
  int mismatch_frames = 0;
  int stop_transitions = 0;
  bool prev_moving_gimbal = false;
  for (const auto & sample : window_) {
    const bool gimbal_moving = std::abs(sample.rate_smooth_dps) > stall_dps_;
    if (sample.target_moving) {
      target_moving_frames++;
      if (!gimbal_moving) {
        stalled_while_moving++;
        if (prev_moving_gimbal) {
          stop_transitions++;
        }
      }
      prev_moving_gimbal = gimbal_moving;
    } else {
      prev_moving_gimbal = false;
    }
    if (sample.cmd_on) {
      cmd_on_frames++;
      if (!gimbal_moving) {
        mismatch_frames++;
      }
    }
  }
  const auto n = static_cast<double>(window_.size());
  const double duration = std::max(1e-3, window_.back().t_seconds - window_.front().t_seconds);
  out.stall_pct = target_moving_frames > 0
                    ? 100.0 * stalled_while_moving / static_cast<double>(target_moving_frames)
                    : -1.0;
  out.stop_rate = stop_transitions / duration;
  out.cmd_on_pct = 100.0 * cmd_on_frames / n;
  out.exec_mismatch_pct = 100.0 * mismatch_frames / n;
  return out;
}

}  // namespace app
}  // namespace sf2
