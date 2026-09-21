#ifndef SF2_CPP__TRACKING__POLYGON_UTILS_HPP
#define SF2_CPP__TRACKING__POLYGON_UTILS_HPP

#include <list>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"

namespace sf2
{
namespace tracking
{

cv::Point polygon_center(const std::vector<cv::Point2f> & polygon);

bool polygon_is_reasonable(
  const std::vector<cv::Point2f> & polygon, const cv::Size & frame_size);

std::vector<cv::Point2f> blend_polygon(
  const std::vector<cv::Point2f> & from, const std::vector<cv::Point2f> & to, double alpha);

cv::Point choose_target_center(
  const std::list<auto_aim::Armor> & armors, const std::list<auto_aim::Target> & targets,
  const cv::Size & frame_size);

// Center of the detection (yellow box) matching name/type that is closest to
// seed; nullopt when no detection matches. Used to aim at what the detector
// actually sees instead of the EKF reprojection.
std::optional<cv::Point> choose_detection_center_near(
  const std::list<auto_aim::Armor> & armors, auto_aim::ArmorName name, auto_aim::ArmorType type,
  const cv::Point2f & seed);

// 检测优先的伺服点选择:先 name+type 精确匹配,退而求其次仅 name 匹配,
// 再退而取任意最近检测;只有列表为空才返回 nullopt(由调用方落到 EKF 预测)。
std::optional<cv::Point> choose_detection_center_trusting(
  const std::list<auto_aim::Armor> & armors, auto_aim::ArmorName name, auto_aim::ArmorType type,
  const cv::Point2f & seed);

double polygon_scale_px(const std::vector<cv::Point2f> & polygon);

double choose_target_scale_px(
  const std::list<auto_aim::Armor> & armors, const std::list<auto_aim::Target> & targets);

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__POLYGON_UTILS_HPP
