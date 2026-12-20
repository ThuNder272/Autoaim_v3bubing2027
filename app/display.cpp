#include "app/display.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

namespace sf2
{
namespace app
{
namespace display
{
namespace
{
const cv::Scalar kDebugTextColor(255, 191, 0);  // BGR bright sky blue (#00BFFF)
}

void draw_polygon(
  cv::Mat & frame, const std::vector<cv::Point2f> & polygon, const cv::Scalar & color,
  int thickness)
{
  if (polygon.empty()) {
    return;
  }
  std::vector<cv::Point> points;
  points.reserve(polygon.size());
  for (const auto & point : polygon) {
    points.emplace_back(static_cast<int>(std::lround(point.x)), static_cast<int>(std::lround(point.y)));
  }
  cv::polylines(frame, points, true, color, thickness);
}

void draw_overlay(
  cv::Mat & frame, const std::vector<vision::Detection2D> & detections,
  const tracking::TrackResult & track_result, const DebugFrameState & debug_state,
  const DisplayConfig & cfg, double fps_value)
{
  for (const auto & detection : detections) {
    cv::rectangle(frame, detection.bbox, cv::Scalar(0, 255, 255), 2);
    if (detection.has_corners) {
      draw_polygon(frame, std::vector<cv::Point2f>(detection.corners.begin(), detection.corners.end()), cv::Scalar(0, 255, 255), 2);
    }
    cv::putText(
      frame, detection.label, {detection.bbox.x, std::max(15, detection.bbox.y - 5)},
      cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 255), 1);
  }

  if (cfg.show_model_plates) {
    for (const auto & polygon : track_result.tracked_polygons) {
      draw_polygon(frame, polygon, cv::Scalar(0, 255, 0), 2);
    }
    if (!track_result.preview_polygon.empty()) {
      draw_polygon(frame, track_result.preview_polygon, cv::Scalar(0, 165, 255), 2);
    }
  }
  if (!track_result.aim_polygon.empty()) {
    draw_polygon(frame, track_result.aim_polygon, cv::Scalar(0, 0, 255), 3);
  }

  if (cfg.show_debug_text) {
    std::vector<std::string> lines;
    lines.reserve(12);
    {
      std::ostringstream oss;
      oss << "fps=" << std::fixed << std::setprecision(1) << fps_value
          << " det=" << debug_state.detection_count
          << " targets=" << debug_state.tracked_target_count;
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "tracker=" << debug_state.tracker_state
          << " aim_valid=" << (debug_state.aim_valid ? 1 : 0)
          << " status=" << debug_state.status;
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "aim=" << debug_state.aim_source
          << " id=" << debug_state.aim_selected_armor_id
          << " cmd=" << debug_state.aim_command_armor_id
          << " delta=" << std::fixed << std::setprecision(1) << debug_state.aim_center_delta_px
          << " reason=" << debug_state.aim_block_reason;
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "preview=" << (debug_state.preview_available ? 1 : 0)
          << " source=" << debug_state.preview_source
          << " id=" << debug_state.preview_selected_armor_id
          << " dt=" << std::setprecision(0) << debug_state.preview_dt_ms << "ms"
          << " delta=" << std::fixed << std::setprecision(1) << debug_state.preview_center_delta_px
          << " age=" << std::setprecision(0) << debug_state.preview_reuse_age_ms << "ms";
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "yaw=" << std::fixed << std::setprecision(2) << debug_state.yaw_deg
          << " pitch=" << debug_state.pitch_deg
          << " dist=" << std::setprecision(2) << debug_state.aim_distance_m
          << " drop=" << std::setprecision(2)
          << debug_state.aim_pitch_drop_rad * 180.0 / CV_PI;
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "pnp=" << debug_state.pnp_source
          << " valid=" << (debug_state.selected_observation_pnp_valid ? 1 : 0)
          << " id=" << debug_state.selected_observation_armor_id
          << " err=" << std::fixed << std::setprecision(2) << debug_state.selected_observation_pnp_error
          << " bbox=" << (debug_state.selected_observation_used_bbox_fallback ? 1 : 0);
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "pose=" << (debug_state.ec_feedback_fresh ? debug_state.pose_source : "offline")
          << "/" << debug_state.pose_lookup_mode
          << " age=" << std::fixed << std::setprecision(1) << debug_state.pose_feedback_age_ms << "ms"
          << " q=" << (debug_state.pose_has_quaternion ? 1 : 0)
          << " tx=" << (debug_state.has_target ? 1 : 0)
          << " fire=" << debug_state.fire_state;
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "pose_yaw=" << std::fixed << std::setprecision(2) << debug_state.pose_yaw_deg
          << " pose_pitch=" << debug_state.pose_pitch_deg
          << " query_age=" << std::setprecision(1) << debug_state.pose_query_age_ms
          << "ms offset=" << debug_state.pose_query_time_offset_ms << "ms";
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "v3 rxB=" << debug_state.uart_rx_bytes
          << " st=" << debug_state.v3_link_state_frames_total
          << " tel=" << debug_state.v3_link_telemetry_frames_total
          << " crc=" << debug_state.v3_link_crc_errors_total
          << " badq=" << debug_state.v3_link_invalid_quaternion_frames_total
          << " sync=" << (debug_state.v3_clock_sync_valid ? 1 : 0)
          << " txRef=" << debug_state.uart_tx_ok;
      lines.push_back(oss.str());
    }
    {
      std::ostringstream oss;
      oss << "fire_req=" << (debug_state.v3_fire_request ? 1 : 0)
          << " reason=" << debug_state.fire_block_reason
          << " stable=" << debug_state.fire_stable_count
          << " err=(" << std::fixed << std::setprecision(2) << debug_state.fire_yaw_error_deg
          << "," << debug_state.fire_pitch_error_deg << ")";
      lines.push_back(oss.str());
    }
    if (!debug_state.label.empty()) {
      std::ostringstream oss;
      oss << "top_det=" << debug_state.label
          << " conf=" << std::fixed << std::setprecision(2) << debug_state.detection_confidence
          << " quad=" << debug_state.quad_confidence;
      lines.push_back(oss.str());
    }

    int y = 18;
    for (const auto & line : lines) {
      cv::putText(
        frame, line, {10, y}, cv::FONT_HERSHEY_SIMPLEX, 0.40, kDebugTextColor, 1);
      y += 17;
    }
  }

  // NOTE: cv::imshow is intentionally NOT called here anymore. The caller
  // (Runtime::run) draws additional overlays (e.g. the latency plot) after this
  // function and then performs the imshow itself. `cfg.window_name` is kept for
  // API compatibility but is no longer used by this function.
}

}  // namespace display
}  // namespace app
}  // namespace sf2
