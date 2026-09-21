#include <gtest/gtest.h>

#include <chrono>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "target.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{

Armor make_stationary_armor(
  const Eigen::Vector3d & xyz_world, double yaw_world, const Eigen::Matrix3d & R_gimbal2world)
{
  const std::vector<cv::Point2f> keypoints{
    {0.0F, 0.0F}, {20.0F, 0.0F}, {20.0F, 10.0F}, {0.0F, 10.0F}};
  Armor armor(9, 1.0F, cv::Rect(0, 0, 20, 10), keypoints);
  armor.xyz_in_world = xyz_world;
  armor.ypr_in_world = {yaw_world, 0.0, 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.xyz_in_gimbal = R_gimbal2world.transpose() * xyz_world;
  const auto gimbal_yaw = tools::eulers(R_gimbal2world, 2, 1, 0)[0];
  armor.ypr_in_gimbal = {tools::limit_rad(yaw_world - gimbal_yaw), 0.0, 0.0};
  armor.ypd_in_gimbal = tools::xyz2ypd(armor.xyz_in_gimbal);
  armor.priority = ArmorPriority::first;
  return armor;
}

}  // namespace

TEST(AimWorldEkf, StationaryTargetDoesNotLearnVelocityDuringGimbalSlew)
{
  const auto t0 = std::chrono::steady_clock::now();
  const auto t1 = t0 + std::chrono::milliseconds(25);
  const Eigen::Vector3d xyz_world{3.0, 0.0, 0.1};
  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R1 =
    tools::rotation_matrix(Eigen::Vector3d{20.0 * CV_PI / 180.0, 0.0, 0.0});
  const auto first_armor = make_stationary_armor(xyz_world, 0.0, R0);
  const auto second_armor = make_stationary_armor(xyz_world, 0.0, R1);
  ASSERT_GT((first_armor.xyz_in_gimbal - second_armor.xyz_in_gimbal).norm(), 0.5);
  ASSERT_LT((first_armor.xyz_in_world - second_armor.xyz_in_world).norm(), 1e-12);

  Eigen::VectorXd p0 = Eigen::VectorXd::Ones(11);
  Target target(
    first_armor, t0, 0.20, 4, p0, OutpostConfig{},
    0.18, 2, 4.0, 8.0, 0.4, TrackingFrame::aim_world);
  target.predict(t1, 20.0 * CV_PI / 180.0, R1.transpose() * R0);
  target.update(second_armor);

  EXPECT_NEAR(target.ekf_x()[1], 0.0, 0.05);
  EXPECT_NEAR(target.ekf_x()[3], 0.0, 0.05);
  EXPECT_NEAR(target.ekf_x()[5], 0.0, 0.05);
}

TEST(AimWorldEkf, LegacyGimbalModeTransformsStateDuringGimbalSlew)
{
  const auto t0 = std::chrono::steady_clock::now();
  const auto t1 = t0 + std::chrono::milliseconds(25);
  const Eigen::Vector3d xyz_world{3.0, 0.0, 0.1};
  const Eigen::Matrix3d R0 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R1 =
    tools::rotation_matrix(Eigen::Vector3d{20.0 * CV_PI / 180.0, 0.0, 0.0});
  const auto first_armor = make_stationary_armor(xyz_world, 0.0, R0);
  Eigen::VectorXd p0 = Eigen::VectorXd::Ones(11);
  Target target(
    first_armor, t0, 0.20, 4, p0, OutpostConfig{},
    0.18, 2, 4.0, 8.0, 0.4, TrackingFrame::gimbal);
  const auto before = target.ekf_x();

  const Eigen::Matrix3d gimbal_dR = R1.transpose() * R0;
  target.predict(t1, 20.0 * CV_PI / 180.0, gimbal_dR);

  const Eigen::Vector3d expected_position =
    gimbal_dR * Eigen::Vector3d{before[0], before[2], before[4]};
  EXPECT_NEAR(target.ekf_x()[0], expected_position[0], 1e-9);
  EXPECT_NEAR(target.ekf_x()[2], expected_position[1], 1e-9);
  EXPECT_NEAR(target.ekf_x()[4], expected_position[2], 1e-9);
  EXPECT_NEAR(
    tools::limit_rad(target.ekf_x()[6] - (before[6] - 20.0 * CV_PI / 180.0)), 0.0, 1e-9);
}

}  // namespace auto_aim
