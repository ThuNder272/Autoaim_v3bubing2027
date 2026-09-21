#include "app/profiler.hpp"

#include <algorithm>
#include <iostream>

namespace sf2
{
namespace app
{

void FrameProfiler::tick_fps()
{
  ++fps_count_;
  const auto now = std::chrono::steady_clock::now();
  const auto elapsed = std::chrono::duration<double>(now - fps_last_time_).count();
  if (elapsed >= 1.0) {
    fps_value_ = static_cast<double>(fps_count_) / elapsed;
    fps_count_ = 0;
    fps_last_time_ = now;
  }
}

void FrameProfiler::accumulate(const FrameTimings & t)
{
  profile_detector_total_ms_ += t.detector_total_ms;
  profile_detector_pre_ms_ += t.detector_pre_ms;
  profile_detector_forward_ms_ += t.detector_forward_ms;
  profile_detector_post_ms_ += t.detector_post_ms;
  profile_track_ms_ += t.track_ms;
  profile_uart_ms_ += t.uart_ms;
  profile_draw_ms_ += t.draw_ms;
  profile_loop_ms_ += t.loop_ms;
  ++profile_count_;
}

void FrameProfiler::report_if_needed(bool profile_timing, int interval_setting)
{
  if (!profile_timing) {
    return;
  }
  const int interval = std::max(1, interval_setting);
  if (profile_count_ < interval) {
    return;
  }
  const double denom = static_cast<double>(profile_count_);
  std::cout
    << "[profile] frames=" << profile_count_
    << " loop=" << profile_loop_ms_ / denom << "ms"
    << " det=" << profile_detector_total_ms_ / denom << "ms"
    << " (pre=" << profile_detector_pre_ms_ / denom
    << ", fwd=" << profile_detector_forward_ms_ / denom
    << ", post=" << profile_detector_post_ms_ / denom << ")"
    << " track=" << profile_track_ms_ / denom << "ms"
    << " uart=" << profile_uart_ms_ / denom << "ms"
    << " draw=" << profile_draw_ms_ / denom << "ms"
    << std::endl;

  profile_count_ = 0;
  profile_detector_total_ms_ = 0.0;
  profile_detector_pre_ms_ = 0.0;
  profile_detector_forward_ms_ = 0.0;
  profile_detector_post_ms_ = 0.0;
  profile_track_ms_ = 0.0;
  profile_uart_ms_ = 0.0;
  profile_draw_ms_ = 0.0;
  profile_loop_ms_ = 0.0;
}

}  // namespace app
}  // namespace sf2
