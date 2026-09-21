#ifndef SF2_CPP__APP__PROFILER_HPP
#define SF2_CPP__APP__PROFILER_HPP

#include <chrono>

namespace sf2
{
namespace app
{

struct FrameTimings
{
  double detector_total_ms = 0.0;
  double detector_pre_ms = 0.0;
  double detector_forward_ms = 0.0;
  double detector_post_ms = 0.0;
  double track_ms = 0.0;
  double uart_ms = 0.0;
  double draw_ms = 0.0;
  double loop_ms = 0.0;
};

class FrameProfiler
{
public:
  void tick_fps();
  double fps_value() const { return fps_value_; }
  void accumulate(const FrameTimings & t);
  void report_if_needed(bool profile_timing, int interval);

private:
  double fps_value_ = 0.0;
  int fps_count_ = 0;
  std::chrono::steady_clock::time_point fps_last_time_ = std::chrono::steady_clock::now();

  int profile_count_ = 0;
  double profile_detector_total_ms_ = 0.0;
  double profile_detector_pre_ms_ = 0.0;
  double profile_detector_forward_ms_ = 0.0;
  double profile_detector_post_ms_ = 0.0;
  double profile_track_ms_ = 0.0;
  double profile_uart_ms_ = 0.0;
  double profile_draw_ms_ = 0.0;
  double profile_loop_ms_ = 0.0;
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__PROFILER_HPP
