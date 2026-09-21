#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <utility>

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>

#include "armor.hpp"

namespace auto_aim
{
class Solver
{
public:
  explicit Solver(const std::string & config_path);

  Eigen::Matrix3d R_gimbal2world() const;

  void set_R_gimbal2world(const Eigen::Quaterniond & q);
  void set_R_gimbal2world(const Eigen::Matrix3d & R);

  bool solve(Armor & armor) const;

  std::vector<cv::Point2f> reproject_armor(
    const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const;

  std::vector<cv::Point2f> reproject_armor_from_gimbal(
    const Eigen::Vector3d & xyz_in_gimbal, double yaw, ArmorType type, ArmorName name) const;

  // Pixel (u,v) to gimbal look: yaw left-positive, pitch z-up (target below image => negative).
  std::pair<double, double> pixel_to_look_rad(double u, double v) const;

  double oupost_reprojection_error(Armor armor, const double & picth);

  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & worldPoints);

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
  double max_pnp_error_ = 5.0;
  // PnP 模型比例校准:dist 偏大(模型比实物大/角点外偏)时按卷尺真值缩小,
  // 如实测 2.15m 测成 2.36m → 0.911。统一作用于 solve 与重投影,保持自洽。
  double armor_model_scale_ = 1.0;
  Eigen::Matrix3d R_gimbal2imubody_;
  Eigen::Matrix3d R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_gimbal2world_;

  std::vector<cv::Point3f> scaled_object_points(ArmorType type) const;

  bool solve_pose(
    const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
    cv::Vec3d & rvec, cv::Vec3d & tvec, double & reprojection_error) const;
  void update_pose_from_rt(Armor & armor, const cv::Vec3d & rvec, const cv::Vec3d & tvec) const;
  double reprojection_error(
    const std::vector<cv::Point3f> & object_points, const std::vector<cv::Point2f> & image_points,
    const cv::Vec3d & rvec, const cv::Vec3d & tvec) const;
  void optimize_yaw(Armor & armor) const;

  double armor_reprojection_error(const Armor & armor, double yaw, const double & inclined) const;
  double SJTU_cost(
    const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
    const double & inclined) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP
