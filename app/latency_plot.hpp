#ifndef SF2_CPP__APP__LATENCY_PLOT_HPP
#define SF2_CPP__APP__LATENCY_PLOT_HPP

#include <cstdint>
#include <deque>
#include <fstream>
#include <string>

#include <opencv2/core.hpp>

namespace sf2
{
namespace app
{

// Configuration for the middle-process latency visualization.
// See the `latency_viz` section in the YAML configs.
struct LatencyPlotConfig
{
  bool enabled = false;         // draw the overlay curves
  double window_seconds = 5.0;  // rolling time window shown in the panels
  bool csv_enabled = false;     // dump samples to CSV for external plotting
  std::string csv_path;         // already-resolved absolute/normalized path
};

// One sample of the vision->EC->motor chain for a single frame.
//
// Currently we can only measure two of the three conceptual values:
//   1. TARGET (vision-sent)   -> target_yaw / target_pitch   (AVAILABLE)
//   2. EC-received            -> NOT measurable yet (needs timestamp echo)
//   3. REAL (motor feedback)  -> real_yaw / real_pitch        (AVAILABLE)
//
// The EC-received curve is intentionally omitted; see the placeholder note in
// LatencyPlot below for how to add it once the EC board echoes send-time back.
struct LatencySample
{
  double t_seconds = 0.0;
  double target_yaw = 0.0;
  double target_pitch = 0.0;
  double real_yaw = 0.0;
  double real_pitch = 0.0;
  bool has_target = false;
  bool feedback_valid = false;
  bool has_yaw_setpoint = false;
  double yaw_setpoint_ecd = 0.0;
  double yaw_encoder = 0.0;
  bool has_yaw_ecd = false;

  // --- FUTURE (placeholder, not populated yet) -------------------------------
  // When the EC board echoes the vision send-timestamp back, the EC-received
  // value can be reconstructed and stored here to draw a third curve and to
  // compute precise one-way transport latency.
  //   double ec_received_yaw = 0.0;
  //   double ec_received_pitch = 0.0;
  //   bool ec_received_valid = false;
};

// Rolling visualization of TARGET (vision-sent) vs REAL (motor feedback)
// yaw/pitch, rendered as two small OpenCV overlay panels, plus an optional CSV
// log. Real-time safe: no extra GUI toolkit, OpenCV drawing only.
class LatencyPlot
{
public:
  explicit LatencyPlot(const LatencyPlotConfig & config);

  bool enabled() const { return config_.enabled || config_.csv_enabled; }
  bool draw_enabled() const { return config_.enabled; }

  // Push one sample per frame. Errors (target - real) are computed internally
  // for the CSV log. Safe to call even when both drawing and CSV are disabled
  // (it becomes a cheap no-op in that case).
  void push(
    std::uint64_t frame_id, double t_seconds, bool has_target, bool feedback_valid,
    double target_yaw, double target_pitch, double real_yaw, double real_pitch,
    double transport_latency_ms = -1.0);
  void push_yaw_ecd(
    double t_seconds, double yaw_encoder, bool has_setpoint, double yaw_setpoint_ecd);

  // Render the two overlay panels (yaw + pitch) onto the frame. No-op when
  // drawing is disabled or there is no data yet.
  void draw(cv::Mat & frame) const;

private:
  LatencyPlotConfig config_;
  std::deque<LatencySample> samples_;
  std::deque<LatencySample> ecd_samples_;
  std::size_t max_samples_ = 4000;
  double latest_latency_ms_ = -1.0;

  std::ofstream csv_stream_;
  bool csv_open_ = false;
  int csv_pending_ = 0;
  int csv_flush_interval_ = 30;

  void trim();
  void open_csv();
  void write_csv_row(
    std::uint64_t frame_id, const LatencySample & sample, double yaw_err, double pitch_err);

  // Draw a single labeled panel (one channel: yaw OR pitch) at pixel rect.
  // target_of / real_of pull the relevant channel out of a sample.
  void draw_panel(
    cv::Mat & frame, const cv::Rect & rect, const std::string & title,
    double (*target_of)(const LatencySample &), double (*real_of)(const LatencySample &)) const;
  void draw_yaw_ecd_panel(cv::Mat & frame, const cv::Rect & rect) const;
};

}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__LATENCY_PLOT_HPP
