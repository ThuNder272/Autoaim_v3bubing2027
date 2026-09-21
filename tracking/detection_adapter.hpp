#ifndef SF2_CPP__TRACKING__DETECTION_ADAPTER_HPP
#define SF2_CPP__TRACKING__DETECTION_ADAPTER_HPP

#include <list>
#include <vector>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "vision/detection_types.hpp"

namespace sf2
{
namespace tracking
{

std::list<auto_aim::Armor> adapt_detections(
  const std::vector<vision::Detection2D> & detections, const cv::Size & frame_size,
  bool use_detector_corners, double bbox_shrink);

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__DETECTION_ADAPTER_HPP
