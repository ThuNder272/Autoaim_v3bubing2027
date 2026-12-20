#ifndef SF2_CPP__APP__DISPLAY_HPP
#define SF2_CPP__APP__DISPLAY_HPP

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "app/debug_frame_state.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "vision/detection_types.hpp"

namespace sf2
{
namespace app
{

struct DisplayConfig
{
  bool show_debug_text = true;
  bool show_tx = true;
  bool show_model_plates = false;  // HUD 是否绘制模型板(全部装甲板投影+预测板)
  std::string window_name = "specific_fire_2_cpp";
};

namespace display
{

void draw_polygon(
  cv::Mat & frame,
  const std::vector<cv::Point2f> & polygon,
  const cv::Scalar & color,
  int thickness);

void draw_overlay(
  cv::Mat & frame,
  const std::vector<vision::Detection2D> & detections,
  const tracking::TrackResult & track_result,
  const DebugFrameState & debug_state,
  const DisplayConfig & cfg,
  double fps_value);

}  // namespace display
}  // namespace app
}  // namespace sf2

#endif  // SF2_CPP__APP__DISPLAY_HPP
