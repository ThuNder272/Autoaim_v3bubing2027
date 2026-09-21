#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
constexpr double LIGHTBAR_LENGTH = 56e-3;     // m
constexpr double BIG_ARMOR_WIDTH = 230e-3;    // m
constexpr double SMALL_ARMOR_WIDTH = 135e-3;  // m

const std::vector<cv::Point3f> BIG_ARMOR_POINTS{
  {0, BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};
const std::vector<cv::Point3f> SMALL_ARMOR_POINTS{
  {0, SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};

Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);

  auto R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto R_camera2gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
  auto t_camera2gimbal_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);
  max_pnp_error_ = yaml["max_pnp_error"] ? yaml["max_pnp_error"].as<double>() : 5.0;
  if (yaml["armor_model_scale"]) {
    armor_model_scale_ = std::clamp(yaml["armor_model_scale"].as<double>(), 0.5, 2.0);
  }
}

std::vector<cv::Point3f> Solver::scaled_object_points(ArmorType type) const
{
  const auto & model = (type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
  if (std::abs(armor_model_scale_ - 1.0) < 1e-9) {
    return model;
  }
  std::vector<cv::Point3f> scaled;
  scaled.reserve(model.size());
  const auto k = static_cast<float>(armor_model_scale_);
  for (const auto & p : model) {
    scaled.emplace_back(p.x * k, p.y * k, p.z * k);
  }
  return scaled;
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

void Solver::set_R_gimbal2world(const Eigen::Matrix3d & R)
{
  R_gimbal2world_ = R;
}

bool Solver::solve_pose(
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
  cv::Vec3d & rvec, cv::Vec3d & tvec, double & reprojection_error_value) const
{
  auto best_error = std::numeric_limits<double>::infinity();
  bool have_solution = false;
  bool have_positive_depth_solution = false;
  cv::Vec3d best_rvec;
  cv::Vec3d best_tvec;

  std::vector<cv::Mat> candidate_rvecs;
  std::vector<cv::Mat> candidate_tvecs;
  cv::Mat candidate_errors;
  try {
    cv::solvePnPGeneric(
      object_points, image_points, camera_matrix_, distort_coeffs_, candidate_rvecs, candidate_tvecs,
      false, cv::SOLVEPNP_IPPE, cv::noArray(), cv::noArray(), candidate_errors);
  } catch (const cv::Exception &) {
    candidate_rvecs.clear();
    candidate_tvecs.clear();
  }

  for (size_t i = 0; i < candidate_rvecs.size() && i < candidate_tvecs.size(); ++i) {
    cv::Vec3d candidate_rvec;
    cv::Vec3d candidate_tvec;
    candidate_rvecs[i].copyTo(candidate_rvec);
    candidate_tvecs[i].copyTo(candidate_tvec);
    const bool positive_depth = candidate_tvec[2] > 1e-6;
    double error = reprojection_error(object_points, image_points, candidate_rvec, candidate_tvec);
    if (candidate_errors.rows * candidate_errors.cols > static_cast<int>(i)) {
      if (candidate_errors.depth() == CV_32F) {
        error = static_cast<double>(candidate_errors.reshape(1, 1).at<float>(static_cast<int>(i)));
      } else if (candidate_errors.depth() == CV_64F) {
        error = candidate_errors.reshape(1, 1).at<double>(static_cast<int>(i));
      }
    }
    if (!have_solution || (!have_positive_depth_solution && positive_depth) ||
        (have_positive_depth_solution == positive_depth && error < best_error)) {
      best_error = error;
      best_rvec = candidate_rvec;
      best_tvec = candidate_tvec;
      have_solution = true;
      have_positive_depth_solution = positive_depth;
    }
  }

  if (!have_solution) {
    cv::Vec3d fallback_rvec;
    cv::Vec3d fallback_tvec;
    const bool ok = cv::solvePnP(
      object_points, image_points, camera_matrix_, distort_coeffs_, fallback_rvec, fallback_tvec,
      false, cv::SOLVEPNP_IPPE);
    if (!ok) {
      return false;
    }
    best_rvec = fallback_rvec;
    best_tvec = fallback_tvec;
    best_error = reprojection_error(object_points, image_points, best_rvec, best_tvec);
    have_solution = true;
  }

  cv::Vec3d refined_rvec = best_rvec;
  cv::Vec3d refined_tvec = best_tvec;
  const bool refined_ok = cv::solvePnP(
    object_points, image_points, camera_matrix_, distort_coeffs_, refined_rvec, refined_tvec, true,
    cv::SOLVEPNP_ITERATIVE);
  if (refined_ok && refined_tvec[2] > 1e-6) {
    const double refined_error =
      reprojection_error(object_points, image_points, refined_rvec, refined_tvec);
    if (refined_error <= best_error) {
      best_rvec = refined_rvec;
      best_tvec = refined_tvec;
      best_error = refined_error;
    }
  }

  rvec = best_rvec;
  tvec = best_tvec;
  reprojection_error_value = best_error;
  return true;
}

void Solver::update_pose_from_rt(Armor & armor, const cv::Vec3d & rvec, const cv::Vec3d & tvec) const
{
  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.ypd_in_gimbal = tools::xyz2ypd(armor.xyz_in_gimbal);

  // 平衡不做yaw优化，因为pitch假设不成立
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);
  if (is_balance) return;

  optimize_yaw(armor);
}

double Solver::reprojection_error(
  const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
  const cv::Vec3d & rvec, const cv::Vec3d & tvec) const
{
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, projected);
  if (projected.size() != image_points.size() || projected.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  double total_error = 0.0;
  for (size_t i = 0; i < projected.size(); ++i) {
    total_error += cv::norm(projected[i] - image_points[i]);
  }
  return total_error / static_cast<double>(projected.size());
}

//solvePnP（获得姿态）
bool Solver::solve(Armor & armor) const
{
  armor.pnp_reprojection_error = -1.0;
  armor.pnp_valid = false;

  const auto object_pts = scaled_object_points(armor.type);

  cv::Vec3d rvec, tvec;
  double error = std::numeric_limits<double>::infinity();
  if (!solve_pose(object_pts, armor.points, rvec, tvec, error)) {
    return false;
  }

  armor.pnp_reprojection_error = error;
  if (max_pnp_error_ > 0.0 && error > max_pnp_error_) {
    return false;
  }

  update_pose_from_rt(armor, rvec, tvec);
  armor.pnp_valid = true;
  return true;
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  const auto object_pts = scaled_object_points(type);
  cv::projectPoints(object_pts, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

std::vector<cv::Point2f> Solver::reproject_armor_from_gimbal(
  const Eigen::Vector3d & xyz_in_gimbal, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2gimbal {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  const Eigen::Vector3d & t_armor2gimbal = xyz_in_gimbal;
  Eigen::Matrix3d R_armor2camera = R_camera2gimbal_.transpose() * R_armor2gimbal;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (t_armor2gimbal - t_camera2gimbal_);

  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  std::vector<cv::Point2f> image_points;
  const auto object_pts = scaled_object_points(type);
  cv::projectPoints(object_pts, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

std::pair<double, double> Solver::pixel_to_look_rad(double u, double v) const
{
  const auto cam = [&](int row, int col) {
    return camera_matrix_.depth() == CV_32F ? static_cast<double>(camera_matrix_.at<float>(row, col))
                                            : camera_matrix_.at<double>(row, col);
  };
  const double fx = std::max(1e-6, cam(0, 0));
  const double fy = std::max(1e-6, cam(1, 1));
  const double cx = cam(0, 2);
  const double cy = cam(1, 2);
  const double look_yaw_rad = std::atan((cx - u) / fx);
  const double look_pitch_rad = std::atan((cy - v) / fy);
  return {look_yaw_rad, look_pitch_rad};
}

double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  const auto object_pts = scaled_object_points(armor.type);

  cv::Vec3d rvec, tvec;
  double solve_error = 0.0;
  if (!solve_pose(object_pts, armor.points, rvec, tvec, solve_error)) {
    return std::numeric_limits<double>::infinity();
  }
  update_pose_from_rt(armor, rvec, tvec);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_pts, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

void Solver::optimize_yaw(Armor & armor) const
{
  Eigen::Vector3d gimbal_ypr = tools::eulers(R_gimbal2world_, 2, 1, 0);

  constexpr double SEARCH_RANGE = 140;  // degree
  auto yaw0 = tools::limit_rad(gimbal_ypr[0] - SEARCH_RANGE / 2 * CV_PI / 180.0);

  auto min_error = 1e10;
  auto best_yaw = armor.ypr_in_world[0];

  for (int i = 0; i < SEARCH_RANGE; i++) {
    double yaw = tools::limit_rad(yaw0 + i * CV_PI / 180.0);
    auto error = armor_reprojection_error(armor, yaw, (i - SEARCH_RANGE / 2) * CV_PI / 180.0);

    if (error < min_error) {
      min_error = error;
      best_yaw = yaw;
    }
  }

  armor.yaw_raw = armor.ypr_in_world[0];
  armor.ypr_in_world[0] = best_yaw;

  const auto sin_yaw = std::sin(best_yaw);
  const auto cos_yaw = std::cos(best_yaw);
  const auto pitch =
    (armor.name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  const auto sin_pitch = std::sin(pitch);
  const auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  const Eigen::Matrix3d R_armor2gimbal = R_gimbal2world_.transpose() * R_armor2world;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
}

double Solver::SJTU_cost(
  const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
  const double & inclined) const
{
  std::size_t size = cv_refs.size();
  std::vector<Eigen::Vector2d> refs;
  std::vector<Eigen::Vector2d> pts;
  for (std::size_t i = 0u; i < size; ++i) {
    refs.emplace_back(cv_refs[i].x, cv_refs[i].y);
    pts.emplace_back(cv_pts[i].x, cv_pts[i].y);
  }
  double cost = 0.;
  for (std::size_t i = 0u; i < size; ++i) {
    std::size_t p = (i + 1u) % size;
    // i - p 构成线段。过程：先移动起点，再补长度，再旋转
    Eigen::Vector2d ref_d = refs[p] - refs[i];  // 标准
    Eigen::Vector2d pt_d = pts[p] - pts[i];
    // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
    double pixel_dis =  // dis 是指方差平面内到原点的距离
      (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm()) +
       std::fabs(ref_d.norm() - pt_d.norm())) /
      ref_d.norm();
    double angular_dis = ref_d.norm() * tools::get_abs_angle(ref_d, pt_d) / ref_d.norm();
    // 平方可能是为了配合 sin 和 cos
    // 弧度差代价（0 度左右占比应该大）
    double cost_i =
      tools::square(pixel_dis * std::sin(inclined)) +
      tools::square(angular_dis * std::cos(inclined)) * 2.0;  // DETECTOR_ERROR_PIXEL_BY_SLOPE
    // 重投影像素误差越大，越相信斜率
    cost += std::sqrt(cost_i);
  }
  return cost;
}

double Solver::armor_reprojection_error(
  const Armor & armor, double yaw, const double & inclined) const
{
  auto image_points = reproject_armor(armor.xyz_in_world, yaw, armor.type, armor.name);
  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  // auto error = SJTU_cost(image_points, armor.points, inclined);

  return error;
}

// 世界坐标到像素坐标的转换
std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  // 如果没有有效点，返回空vector
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}
}  // namespace auto_aim
