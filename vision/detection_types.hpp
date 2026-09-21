#ifndef SF2_CPP__VISION__DETECTION_TYPES_HPP
#define SF2_CPP__VISION__DETECTION_TYPES_HPP

#include <array>
#include <opencv2/core.hpp>
#include <string>

namespace sf2
{
namespace vision
{

struct Detection2D
{
  cv::Rect bbox;
  std::array<cv::Point2f, 4> corners {};
  bool has_corners = false;
  float confidence = 0.0F;
  float quad_confidence = 0.0F;
  int color_id = -1;
  int num_id = -1;
  std::string label;

  cv::Point2f center() const
  {
    return {
      bbox.x + bbox.width * 0.5F,
      bbox.y + bbox.height * 0.5F};
  }
};

}  // namespace vision
}  // namespace sf2

#endif  // SF2_CPP__VISION__DETECTION_TYPES_HPP
