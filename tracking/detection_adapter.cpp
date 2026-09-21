#include "tracking/detection_adapter.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace sf2
{
namespace tracking
{
namespace
{
auto_aim::ArmorName map_name(int num_id)
{
  switch (num_id) {
    case 0:
      return auto_aim::ArmorName::sentry;
    case 1:
      return auto_aim::ArmorName::one;
    case 2:
      return auto_aim::ArmorName::two;
    case 3:
      return auto_aim::ArmorName::three;
    case 4:
      return auto_aim::ArmorName::four;
    case 5:
      return auto_aim::ArmorName::five;
    case 6:
      return auto_aim::ArmorName::outpost;
    case 7:
      return auto_aim::ArmorName::base;
    case 8:
      return auto_aim::ArmorName::base;
    default:
      return auto_aim::ArmorName::not_armor;
  }
}

auto_aim::ArmorType map_type(const vision::Detection2D & detection, auto_aim::ArmorName name)
{
  if (detection.num_id == 8) {
    return auto_aim::ArmorType::big;
  }
  if (name == auto_aim::ArmorName::base) {
    return auto_aim::ArmorType::small;
  }
  if (name == auto_aim::ArmorName::one) {
    return auto_aim::ArmorType::big;
  }
  return auto_aim::ArmorType::small;
}

auto_aim::ArmorPriority map_priority(auto_aim::ArmorName name)
{
  switch (name) {
    case auto_aim::ArmorName::one:
    case auto_aim::ArmorName::two:
    case auto_aim::ArmorName::three:
    case auto_aim::ArmorName::four:
    case auto_aim::ArmorName::five:
      return auto_aim::ArmorPriority::first;
    case auto_aim::ArmorName::sentry:
    case auto_aim::ArmorName::outpost:
      return auto_aim::ArmorPriority::second;
    case auto_aim::ArmorName::base:
    case auto_aim::ArmorName::not_armor:
    default:
      return auto_aim::ArmorPriority::fifth;
  }
}

std::vector<cv::Point2f> bbox_to_quad(
  const cv::Rect & bbox, const cv::Size & frame_size, auto_aim::ArmorType type, double shrink_ratio)
{
  const double ratio = std::clamp(shrink_ratio, 0.1, 1.0);
  const double cx = bbox.x + bbox.width * 0.5;
  const double cy = bbox.y + bbox.height * 0.5;
  double width = bbox.width * ratio;
  double height = bbox.height * ratio;

  const double expected_ratio =
    (type == auto_aim::ArmorType::big) ? (230.0 / 56.0) : (135.0 / 56.0);
  const double current_ratio = width / std::max(1.0, height);
  if (current_ratio > expected_ratio) {
    width = height * expected_ratio;
  } else {
    height = width / expected_ratio;
  }

  const double x1 = std::clamp(cx - width * 0.5, 0.0, static_cast<double>(frame_size.width - 1));
  const double y1 = std::clamp(cy - height * 0.5, 0.0, static_cast<double>(frame_size.height - 1));
  const double x2 = std::clamp(cx + width * 0.5, 0.0, static_cast<double>(frame_size.width - 1));
  const double y2 = std::clamp(cy + height * 0.5, 0.0, static_cast<double>(frame_size.height - 1));

  return {
    cv::Point2f(static_cast<float>(x1), static_cast<float>(y1)),
    cv::Point2f(static_cast<float>(x2), static_cast<float>(y1)),
    cv::Point2f(static_cast<float>(x2), static_cast<float>(y2)),
    cv::Point2f(static_cast<float>(x1), static_cast<float>(y2))};
}

std::vector<cv::Point2f> to_vector(const std::array<cv::Point2f, 4> & corners)
{
  return {corners[0], corners[1], corners[2], corners[3]};
}
}  // namespace

std::list<auto_aim::Armor> adapt_detections(
  const std::vector<vision::Detection2D> & detections, const cv::Size & frame_size,
  bool use_detector_corners, double bbox_shrink)
{
  std::list<auto_aim::Armor> armors;
  for (const auto & detection : detections) {
    if (detection.bbox.width <= 0 || detection.bbox.height <= 0) {
      continue;
    }

    const auto name = map_name(detection.num_id);
    if (name == auto_aim::ArmorName::not_armor) {
      continue;
    }

    const auto type = map_type(detection, name);
    const bool use_detection_corners = use_detector_corners && detection.has_corners;
    const auto armor_points = use_detection_corners
                                ? to_vector(detection.corners)
                                : bbox_to_quad(detection.bbox, frame_size, type, bbox_shrink);

    auto armor = auto_aim::Armor(
      detection.color_id, detection.num_id,
      detection.quad_confidence > 0.0F ? detection.quad_confidence : detection.confidence,
      detection.bbox, armor_points);
    armor.name = name;
    armor.type = type;
    armor.priority = map_priority(name);
    armor.class_id = detection.num_id;
    armor.box = detection.bbox;
    armor.confidence =
      detection.quad_confidence > 0.0F ? detection.quad_confidence : detection.confidence;
    armor.pnp_used_bbox_fallback = !use_detection_corners;
    armor.center_norm = {
      armor.center.x / static_cast<float>(std::max(1, frame_size.width)),
      armor.center.y / static_cast<float>(std::max(1, frame_size.height))};
    armor.duplicated = false;
    armors.emplace_back(armor);
  }
  return armors;
}

}  // namespace tracking
}  // namespace sf2
