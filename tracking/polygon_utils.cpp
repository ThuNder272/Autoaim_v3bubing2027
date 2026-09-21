#include "tracking/polygon_utils.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace sf2
{
namespace tracking
{

cv::Point polygon_center(const std::vector<cv::Point2f> & polygon)
{
  if (polygon.empty()) {
    return {};
  }
  cv::Point2f sum(0.0F, 0.0F);
  for (const auto & point : polygon) {
    sum += point;
  }
  sum *= 1.0F / static_cast<float>(polygon.size());
  return {static_cast<int>(std::lround(sum.x)), static_cast<int>(std::lround(sum.y))};
}

bool polygon_is_reasonable(
  const std::vector<cv::Point2f> & polygon, const cv::Size & frame_size)
{
  if (polygon.size() != 4) {
    return false;
  }

  const float min_x = -static_cast<float>(frame_size.width) * 0.25F;
  const float max_x = static_cast<float>(frame_size.width) * 1.25F;
  const float min_y = -static_cast<float>(frame_size.height) * 0.25F;
  const float max_y = static_cast<float>(frame_size.height) * 1.25F;
  for (const auto & point : polygon) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return false;
    }
    if (point.x < min_x || point.x > max_x || point.y < min_y || point.y > max_y) {
      return false;
    }
  }
  return true;
}

std::vector<cv::Point2f> blend_polygon(
  const std::vector<cv::Point2f> & from, const std::vector<cv::Point2f> & to, double alpha)
{
  if (from.size() != to.size() || from.empty()) {
    return to;
  }

  std::vector<cv::Point2f> blended;
  blended.reserve(to.size());
  const float a = static_cast<float>(std::clamp(alpha, 0.0, 1.0));
  const float b = 1.0F - a;
  for (size_t i = 0; i < to.size(); ++i) {
    blended.emplace_back(from[i] * b + to[i] * a);
  }
  return blended;
}

cv::Point choose_target_center(
  const std::list<auto_aim::Armor> & armors, const std::list<auto_aim::Target> & targets,
  const cv::Size & frame_size)
{
  if (!targets.empty()) {
    const auto & target = targets.front();
    for (const auto & armor : armors) {
      if (armor.name == target.name && armor.type == target.armor_type) {
        return {
          static_cast<int>(std::lround(armor.center.x)),
          static_cast<int>(std::lround(armor.center.y))};
      }
    }
  }

  if (!armors.empty()) {
    const auto & armor = armors.front();
    return {
      static_cast<int>(std::lround(armor.center.x)),
      static_cast<int>(std::lround(armor.center.y))};
  }

  return {frame_size.width / 2, frame_size.height / 2};
}

std::optional<cv::Point> choose_detection_center_near(
  const std::list<auto_aim::Armor> & armors, auto_aim::ArmorName name, auto_aim::ArmorType type,
  const cv::Point2f & seed)
{
  std::optional<cv::Point> nearest;
  double nearest_distance_sq = 0.0;
  for (const auto & armor : armors) {
    if (armor.name != name || armor.type != type) {
      continue;
    }
    const cv::Point2f center(armor.center.x, armor.center.y);
    const double distance_sq =
      static_cast<double>(center.x - seed.x) * (center.x - seed.x) +
      static_cast<double>(center.y - seed.y) * (center.y - seed.y);
    if (!nearest.has_value() || distance_sq < nearest_distance_sq) {
      nearest_distance_sq = distance_sq;
      nearest = {
        static_cast<int>(std::lround(center.x)), static_cast<int>(std::lround(center.y))};
    }
  }
  return nearest;
}

std::optional<cv::Point> choose_detection_center_trusting(
  const std::list<auto_aim::Armor> & armors, auto_aim::ArmorName name, auto_aim::ArmorType type,
  const cv::Point2f & seed)
{
  const auto nearest_by_predicate = [&armors, &seed](auto && predicate) {
    std::optional<cv::Point> nearest;
    double nearest_distance_sq = 0.0;
    for (const auto & armor : armors) {
      if (!predicate(armor)) {
        continue;
      }
      const cv::Point2f center(armor.center.x, armor.center.y);
      const double distance_sq =
        static_cast<double>(center.x - seed.x) * (center.x - seed.x) +
        static_cast<double>(center.y - seed.y) * (center.y - seed.y);
      if (!nearest.has_value() || distance_sq < nearest_distance_sq) {
        nearest_distance_sq = distance_sq;
        nearest = {
          static_cast<int>(std::lround(center.x)), static_cast<int>(std::lround(center.y))};
      }
    }
    return nearest;
  };

  if (const auto exact = nearest_by_predicate([&](const auto_aim::Armor & a) {
        return a.name == name && a.type == type;
      })) {
    return exact;
  }
  if (const auto same_name =
        nearest_by_predicate([&](const auto_aim::Armor & a) { return a.name == name; })) {
    return same_name;
  }
  return nearest_by_predicate([](const auto_aim::Armor &) { return true; });
}

double polygon_scale_px(const std::vector<cv::Point2f> & polygon){
  if (polygon.empty()) {
    return 0.0;
  }
  const auto bbox = cv::boundingRect(polygon);
  return static_cast<double>(std::max(bbox.width, bbox.height));
}

double choose_target_scale_px(
  const std::list<auto_aim::Armor> & armors, const std::list<auto_aim::Target> & targets)
{
  if (!targets.empty()) {
    const auto & target = targets.front();
    for (const auto & armor : armors) {
      if (armor.name == target.name && armor.type == target.armor_type) {
        return static_cast<double>(std::max(armor.box.width, armor.box.height));
      }
    }
  }

  if (!armors.empty()) {
    const auto & armor = armors.front();
    return static_cast<double>(std::max(armor.box.width, armor.box.height));
  }

  return 0.0;
}

}  // namespace tracking
}  // namespace sf2
