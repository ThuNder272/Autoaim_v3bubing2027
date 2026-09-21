#include "app/latency_plot.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace sf2
{
namespace app
{

namespace
{
const cv::Scalar kTargetColor(255, 0, 0);   // BGR blue  -> vision-sent target
const cv::Scalar kRealColor(0, 255, 0);     // BGR green -> motor real feedback
const cv::Scalar kTextColor(0, 255, 255);    // BGR bright yellow
const cv::Scalar kAxisColor(90, 90, 90);
const cv::Scalar kPanelColor(20, 20, 20);
constexpr double kPanelAlpha = 0.55;

double sample_target_yaw(const LatencySample & s) { return s.target_yaw; }
double sample_real_yaw(const LatencySample & s) { return s.real_yaw; }
double sample_target_pitch(const LatencySample & s) { return s.target_pitch; }
double sample_real_pitch(const LatencySample & s) { return s.real_pitch; }
}  // namespace

LatencyPlot::LatencyPlot(const LatencyPlotConfig & config)
: config_(config)
{
  if (config_.csv_enabled && !config_.csv_path.empty()) {
    open_csv();
  }
}

void LatencyPlot::open_csv()
{
  try {
    const auto path = std::filesystem::path(config_.csv_path);
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }
    csv_stream_.open(config_.csv_path, std::ios::out | std::ios::trunc);
    if (!csv_stream_.is_open()) {
      std::cerr << "[latency_viz] failed to open " << config_.csv_path << std::endl;
      return;
    }
    csv_stream_
      << "frame_id,t_s,has_target,feedback_valid,target_yaw_deg,target_pitch_deg,"
      << "real_yaw_deg,real_pitch_deg,yaw_err_deg,pitch_err_deg,"
      << "yaw_encoder,yaw_setpoint_ecd,has_yaw_setpoint\n";
    csv_open_ = true;
    std::cout << "[latency_viz] writing latency log to " << config_.csv_path << std::endl;
  } catch (const std::exception & e) {
    std::cerr << "[latency_viz] failed to initialize csv output: " << e.what() << std::endl;
  }
}

void LatencyPlot::push(
  std::uint64_t frame_id, double t_seconds, bool has_target, bool feedback_valid,
  double target_yaw, double target_pitch, double real_yaw, double real_pitch,
  double transport_latency_ms)
{
  if (!enabled()) {
    return;
  }

  LatencySample sample;
  sample.t_seconds = t_seconds;
  sample.target_yaw = target_yaw;
  sample.target_pitch = target_pitch;
  sample.real_yaw = real_yaw;
  sample.real_pitch = real_pitch;
  sample.has_target = has_target;
  sample.feedback_valid = feedback_valid;

  if (transport_latency_ms >= 0.0) {
    latest_latency_ms_ = transport_latency_ms;
  }

  if (config_.enabled) {
    samples_.push_back(sample);
    trim();
  }

  if (csv_open_) {
    const double yaw_err = target_yaw - real_yaw;
    const double pitch_err = target_pitch - real_pitch;
    write_csv_row(frame_id, sample, yaw_err, pitch_err);
  }
}

void LatencyPlot::push_yaw_ecd(
  double t_seconds, double yaw_encoder, bool has_setpoint, double yaw_setpoint_ecd)
{
  if (!enabled()) {
    return;
  }
  LatencySample sample;
  sample.t_seconds = t_seconds;
  sample.has_yaw_ecd = true;
  sample.yaw_encoder = yaw_encoder;
  sample.has_yaw_setpoint = has_setpoint;
  sample.yaw_setpoint_ecd = yaw_setpoint_ecd;
  sample.feedback_valid = true;
  if (config_.enabled) {
    ecd_samples_.push_back(sample);
    const double window = std::max(0.1, config_.window_seconds);
    while (!ecd_samples_.empty() &&
           (t_seconds - ecd_samples_.front().t_seconds) > window) {
      ecd_samples_.pop_front();
    }
    while (ecd_samples_.size() > max_samples_) {
      ecd_samples_.pop_front();
    }
  }
  if (csv_open_) {
    write_csv_row(0, sample, 0.0, 0.0);
  }
}

void LatencyPlot::trim()
{
  const double window = std::max(0.1, config_.window_seconds);
  const double newest = samples_.back().t_seconds;
  while (!samples_.empty() && (newest - samples_.front().t_seconds) > window) {
    samples_.pop_front();
  }
  while (samples_.size() > max_samples_) {
    samples_.pop_front();
  }
}

void LatencyPlot::write_csv_row(
  std::uint64_t frame_id, const LatencySample & sample, double yaw_err, double pitch_err)
{
  csv_stream_ << frame_id << ','
              << std::fixed << std::setprecision(6) << sample.t_seconds << ','
              << (sample.has_target ? 1 : 0) << ','
              << (sample.feedback_valid ? 1 : 0) << ','
              << std::setprecision(4) << sample.target_yaw << ','
              << sample.target_pitch << ','
              << sample.real_yaw << ','
              << sample.real_pitch << ','
              << yaw_err << ','
              << pitch_err << ','
              << std::setprecision(1) << sample.yaw_encoder << ','
              << sample.yaw_setpoint_ecd << ','
              << (sample.has_yaw_setpoint ? 1 : 0) << '\n';
  if (++csv_pending_ >= std::max(1, csv_flush_interval_)) {
    csv_stream_.flush();
    csv_pending_ = 0;
  }
}

void LatencyPlot::draw(cv::Mat & frame) const
{
  if (!config_.enabled || frame.empty()) {
    return;
  }

  const int margin = 10;
  const int panel_w = std::min(280, std::max(160, frame.cols / 3));
  const int panel_h = 92;
  const int x = frame.cols - panel_w - margin;
  const int yaw_y = margin;
  const int pitch_y = margin + panel_h + margin;
  const int ecd_y = pitch_y + panel_h + margin;

  if (samples_.size() >= 2) {
    draw_panel(
      frame, cv::Rect(x, yaw_y, panel_w, panel_h), "YAW deg (blue=tx  green=real)",
      &sample_target_yaw, &sample_real_yaw);
    draw_panel(
      frame, cv::Rect(x, pitch_y, panel_w, panel_h), "PITCH deg (blue=tx  green=real)",
      &sample_target_pitch, &sample_real_pitch);
  }
  if (ecd_samples_.size() >= 2) {
    draw_yaw_ecd_panel(frame, cv::Rect(x, ecd_y, panel_w, panel_h));
  }

  const int latency_y =
    (ecd_samples_.size() >= 2 ? ecd_y : pitch_y) + panel_h + 4;
  std::ostringstream lat_oss;
  if (latest_latency_ms_ >= 0.0) {
    lat_oss << std::fixed << std::setprecision(1) << "latency=" << latest_latency_ms_ << "ms";
  } else {
    lat_oss << "latency=n/a (needs EC fw update)";
  }
  cv::putText(
    frame, lat_oss.str(), cv::Point(x, latency_y + 12),
    cv::FONT_HERSHEY_SIMPLEX, 0.40, kTextColor, 1, cv::LINE_AA);
}

void LatencyPlot::draw_panel(
  cv::Mat & frame, const cv::Rect & rect_in, const std::string & title,
  double (*target_of)(const LatencySample &), double (*real_of)(const LatencySample &)) const
{
  // Clamp panel to frame bounds.
  cv::Rect rect = rect_in & cv::Rect(0, 0, frame.cols, frame.rows);
  if (rect.width < 40 || rect.height < 30) {
    return;
  }

  // Semi-transparent dark background so the curves stay readable.
  {
    cv::Mat roi = frame(rect);
    cv::Mat bg(roi.size(), roi.type(), kPanelColor);
    cv::addWeighted(bg, kPanelAlpha, roi, 1.0 - kPanelAlpha, 0.0, roi);
  }
  cv::rectangle(frame, rect, kAxisColor, 1);

  const int pad_left = 6;
  const int pad_right = 6;
  const int pad_top = 16;   // room for the title line
  const int pad_bottom = 16;  // room for the numeric readout line
  const int plot_x0 = rect.x + pad_left;
  const int plot_x1 = rect.x + rect.width - pad_right;
  const int plot_y0 = rect.y + pad_top;
  const int plot_y1 = rect.y + rect.height - pad_bottom;
  if (plot_x1 - plot_x0 < 10 || plot_y1 - plot_y0 < 10) {
    return;
  }

  cv::putText(
    frame, title, cv::Point(rect.x + 4, rect.y + 12), cv::FONT_HERSHEY_SIMPLEX, 0.34,
    kTextColor, 1, cv::LINE_AA);

  // Determine time and value range over the visible samples.
  const double t_newest = samples_.back().t_seconds;
  const double t_oldest = samples_.front().t_seconds;
  const double t_span = std::max(1e-6, t_newest - t_oldest);

  double v_min = std::numeric_limits<double>::max();
  double v_max = std::numeric_limits<double>::lowest();
  for (const auto & s : samples_) {
    const double tv = target_of(s);
    v_min = std::min(v_min, tv);
    v_max = std::max(v_max, tv);
    if (s.feedback_valid) {
      const double rv = real_of(s);
      v_min = std::min(v_min, rv);
      v_max = std::max(v_max, rv);
    }
  }
  if (v_min > v_max) {  // no data
    return;
  }
  if (v_max - v_min < 1e-3) {  // avoid zero-height scale
    v_min -= 0.5;
    v_max += 0.5;
  }
  const double v_span = v_max - v_min;

  const auto map_x = [&](double t) {
    const double f = (t - t_oldest) / t_span;
    return plot_x0 + static_cast<int>(std::lround(f * (plot_x1 - plot_x0)));
  };
  const auto map_y = [&](double v) {
    const double f = (v - v_min) / v_span;  // 0 at bottom, 1 at top
    return plot_y1 - static_cast<int>(std::lround(f * (plot_y1 - plot_y0)));
  };

  // Target (vision-sent) curve: always valid.
  {
    std::vector<cv::Point> pts;
    pts.reserve(samples_.size());
    for (const auto & s : samples_) {
      pts.emplace_back(map_x(s.t_seconds), map_y(target_of(s)));
    }
    if (pts.size() >= 2) {
      cv::polylines(frame, pts, false, kTargetColor, 1, cv::LINE_AA);
    }
  }

  // Real (motor feedback) curve: break the line across invalid segments.
  {
    std::vector<cv::Point> segment;
    for (const auto & s : samples_) {
      if (s.feedback_valid) {
        segment.emplace_back(map_x(s.t_seconds), map_y(real_of(s)));
      } else if (!segment.empty()) {
        if (segment.size() >= 2) {
          cv::polylines(frame, segment, false, kRealColor, 1, cv::LINE_AA);
        }
        segment.clear();
      }
    }
    if (segment.size() >= 2) {
      cv::polylines(frame, segment, false, kRealColor, 1, cv::LINE_AA);
    }
  }

  // Numeric readout: current target, real, and instantaneous error.
  const LatencySample & last = samples_.back();
  const double tgt = target_of(last);
  const double real = real_of(last);
  const double err = tgt - real;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "tx=" << tgt << " re=";
  if (last.feedback_valid) {
    oss << real << " err=" << err;
  } else {
    oss << "n/a";
  }
  cv::putText(
    frame, oss.str(), cv::Point(rect.x + 4, rect.y + rect.height - 4),
    cv::FONT_HERSHEY_SIMPLEX, 0.34, kTextColor, 1, cv::LINE_AA);
}

void LatencyPlot::draw_yaw_ecd_panel(cv::Mat & frame, const cv::Rect & rect_in) const
{
  cv::Rect rect = rect_in & cv::Rect(0, 0, frame.cols, frame.rows);
  if (rect.width < 40 || rect.height < 30 || ecd_samples_.size() < 2) {
    return;
  }
  {
    cv::Mat roi = frame(rect);
    cv::Mat bg(roi.size(), roi.type(), kPanelColor);
    cv::addWeighted(bg, kPanelAlpha, roi, 1.0 - kPanelAlpha, 0.0, roi);
  }
  cv::rectangle(frame, rect, kAxisColor, 1);
  cv::putText(
    frame, "YAW ecd (blue=set  green=real)", cv::Point(rect.x + 4, rect.y + 12),
    cv::FONT_HERSHEY_SIMPLEX, 0.34, kTextColor, 1, cv::LINE_AA);

  const int plot_x0 = rect.x + 6;
  const int plot_x1 = rect.x + rect.width - 6;
  const int plot_y0 = rect.y + 16;
  const int plot_y1 = rect.y + rect.height - 16;
  if (plot_x1 - plot_x0 < 10 || plot_y1 - plot_y0 < 10) {
    return;
  }

  const double t_newest = ecd_samples_.back().t_seconds;
  const double t_oldest = ecd_samples_.front().t_seconds;
  const double t_span = std::max(1e-6, t_newest - t_oldest);
  double v_min = std::numeric_limits<double>::max();
  double v_max = std::numeric_limits<double>::lowest();
  for (const auto & s : ecd_samples_) {
    v_min = std::min(v_min, s.yaw_encoder);
    v_max = std::max(v_max, s.yaw_encoder);
    if (s.has_yaw_setpoint) {
      v_min = std::min(v_min, s.yaw_setpoint_ecd);
      v_max = std::max(v_max, s.yaw_setpoint_ecd);
    }
  }
  if (v_max - v_min < 1.0) {
    v_min -= 1.0;
    v_max += 1.0;
  }
  const double v_span = v_max - v_min;
  const auto map_x = [&](double t) {
    const double f = (t - t_oldest) / t_span;
    return plot_x0 + static_cast<int>(std::lround(f * (plot_x1 - plot_x0)));
  };
  const auto map_y = [&](double v) {
    const double f = (v - v_min) / v_span;
    return plot_y1 - static_cast<int>(std::lround(f * (plot_y1 - plot_y0)));
  };

  std::vector<cv::Point> set_pts;
  std::vector<cv::Point> real_pts;
  for (const auto & s : ecd_samples_) {
    real_pts.emplace_back(map_x(s.t_seconds), map_y(s.yaw_encoder));
    if (s.has_yaw_setpoint) {
      set_pts.emplace_back(map_x(s.t_seconds), map_y(s.yaw_setpoint_ecd));
    }
  }
  if (set_pts.size() >= 2) {
    cv::polylines(frame, set_pts, false, kTargetColor, 1, cv::LINE_AA);
  }
  if (real_pts.size() >= 2) {
    cv::polylines(frame, real_pts, false, kRealColor, 1, cv::LINE_AA);
  }

  const auto & last = ecd_samples_.back();
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(0) << "re=" << last.yaw_encoder << " set=";
  if (last.has_yaw_setpoint) {
    oss << last.yaw_setpoint_ecd;
  } else {
    oss << "none";
  }
  cv::putText(
    frame, oss.str(), cv::Point(rect.x + 4, rect.y + rect.height - 4),
    cv::FONT_HERSHEY_SIMPLEX, 0.34, kTextColor, 1, cv::LINE_AA);
}

}  // namespace app
}  // namespace sf2
