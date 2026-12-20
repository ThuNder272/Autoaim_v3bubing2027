#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "target.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
constexpr double kRadius = 0.2765;
constexpr double kCenterX = 5.0;
constexpr double kCenterY = 0.0;
constexpr double kCenterZ = 0.5;

Armor make_outpost_armor(double yaw, double z, double cx, double cy)
{
  const std::vector<cv::Point2f> kps{{0.f, 0.f}, {20.f, 0.f}, {20.f, 10.f}, {0.f, 10.f}};
  Armor armor(18, 1.0f, cv::Rect(0, 0, 20, 10), kps);
  armor.xyz_in_world = {cx - kRadius * std::cos(yaw), cy - kRadius * std::sin(yaw), z};
  armor.ypr_in_world = {yaw, 0.0, 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.xyz_in_gimbal = armor.xyz_in_world;
  armor.ypr_in_gimbal = armor.ypr_in_world;
  armor.ypd_in_gimbal = armor.ypd_in_world;
  return armor;
}

Armor make_outpost_armor(double yaw)
{
  return make_outpost_armor(yaw, kCenterZ, kCenterX, kCenterY);
}

Target make_outpost_target(const OutpostConfig & config, double yaw0)
{
  const auto armor = make_outpost_armor(yaw0);
  Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
  return Target(armor, std::chrono::steady_clock::now(), kRadius, 3, P0_dig, config);
}

void feed_yaw_sequence(Target & target, double start, double step, int count)
{
  for (int i = 0; i < count; ++i) {
    target.update(make_outpost_armor(start + i * step));
  }
}

Armor make_normal_armor(double yaw, double z, double cx, double cy, double radius)
{
  const std::vector<cv::Point2f> kps{{0.f, 0.f}, {20.f, 0.f}, {20.f, 10.f}, {0.f, 10.f}};
  Armor armor(3, 1.0f, cv::Rect(0, 0, 20, 10), kps);
  armor.xyz_in_world = {cx - radius * std::cos(yaw), cy - radius * std::sin(yaw), z};
  armor.ypr_in_world = {yaw, 0.0, 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.xyz_in_gimbal = armor.xyz_in_world;
  armor.ypr_in_gimbal = armor.ypr_in_world;
  armor.ypd_in_gimbal = armor.ypd_in_world;
  return armor;
}

double plate_xy_radius(const Eigen::Vector4d & plate, const Eigen::VectorXd & x)
{
  return std::hypot(plate[0] - x[0], plate[1] - x[2]);
}

void expect_invalid_dt_does_not_apply_fixed_prior(double dt)
{
  OutpostConfig config;
  config.validate();
  auto target = make_outpost_target(config, 0.0);
  feed_yaw_sequence(target, 0.0, 0.03, 30);
  ASSERT_EQ(target.outpost_direction(), OutpostDirection::counter_clockwise);

  const double omega_before = target.ekf_x()[7];
  target.predict(dt);
  const double omega_after = target.ekf_x()[7];

  EXPECT_NEAR(omega_after, omega_before, 1e-12);
  EXPECT_GT(std::abs(omega_after - config.fixed_omega_rad_s), 1e-9);
  EXPECT_GT(std::abs(omega_after + config.fixed_omega_rad_s), 1e-9);
  if (std::abs(omega_before) > 1e-9) {
    EXPECT_GT(std::abs(omega_after), 1e-9);
  }
}
}  // namespace

TEST(OutpostTarget, IncreasingYawAppliesPositiveOmegaPrior)
{
  OutpostConfig config;
  config.validate();
  auto target = make_outpost_target(config, 0.0);
  feed_yaw_sequence(target, 0.0, 0.03, 30);
  ASSERT_EQ(target.outpost_direction(), OutpostDirection::counter_clockwise);
  target.predict(0.01);
  EXPECT_NEAR(target.ekf_x()[7], config.fixed_omega_rad_s, 1e-9);
}

TEST(OutpostTarget, DecreasingYawAppliesNegativeOmegaPrior)
{
  OutpostConfig config;
  config.validate();
  auto target = make_outpost_target(config, 0.0);
  feed_yaw_sequence(target, 0.0, -0.03, 30);
  ASSERT_EQ(target.outpost_direction(), OutpostDirection::clockwise);
  target.predict(0.01);
  EXPECT_NEAR(target.ekf_x()[7], -config.fixed_omega_rad_s, 1e-9);
}

TEST(OutpostTarget, StaticYawAppliesZeroOmegaPrior)
{
  OutpostConfig config;
  config.validate();
  auto target = make_outpost_target(config, 0.2);
  feed_yaw_sequence(target, 0.2, 0.0, 30);
  ASSERT_EQ(target.outpost_direction(), OutpostDirection::stable);
  target.predict(0.01);
  EXPECT_NEAR(target.ekf_x()[7], 0.0, 1e-9);
}

TEST(OutpostTarget, NormalTargetOmegaRemainsEkfValue)
{
  Target target(1.0, 1.23, 0.2, 0.0);
  ASSERT_NE(target.name, ArmorName::outpost);
  const double omega = target.ekf_x()[7];
  target.predict(0.01);
  EXPECT_NEAR(target.ekf_x()[7], omega, 1e-9);
}

TEST(OutpostTarget, ZeroDtDoesNotApplyFixedOmegaPrior)
{
  expect_invalid_dt_does_not_apply_fixed_prior(0.0);
}

TEST(OutpostTarget, NegativeDtDoesNotApplyFixedOmegaPrior)
{
  expect_invalid_dt_does_not_apply_fixed_prior(-0.01);
}

TEST(OutpostTarget, NonFiniteDtDoesNotApplyFixedOmegaPrior)
{
  expect_invalid_dt_does_not_apply_fixed_prior(std::numeric_limits<double>::quiet_NaN());
}

TEST(OutpostTarget, IndependentPlateHeightsBecomeObservable)
{
  OutpostConfig config;
  config.validate();
  constexpr double cx = 2.0;
  constexpr double cy = 0.0;
  constexpr double cz = 0.0;
  const auto armor0 = make_outpost_armor(0.0, cz, cx, cy);
  Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0.1, 0.1}};
  Target target(armor0, std::chrono::steady_clock::now(), kRadius, 3, P0_dig, config);

  const double yaw1 = 2.0 * CV_PI / 3.0;
  const double yaw2 = -2.0 * CV_PI / 3.0;
  target.update(make_outpost_armor(yaw1, 0.05, cx, cy));
  target.update(make_outpost_armor(yaw2, -0.04, cx, cy));

  const auto x = target.ekf_x();
  EXPECT_GT(std::abs(x[9]), 1e-6);
  EXPECT_GT(std::abs(x[10]), 1e-6);
  EXPECT_GT(x[9], 0.0);
  EXPECT_LT(x[10], 0.0);

  const auto plates = target.armor_xyza_list();
  ASSERT_EQ(plates.size(), 3u);
  EXPECT_GT(std::abs(plates[0][2] - plates[1][2]), 1e-6);
  EXPECT_GT(std::abs(plates[0][2] - plates[2][2]), 1e-6);
  EXPECT_GT(std::abs(plates[1][2] - plates[2][2]), 1e-6);
}

TEST(OutpostTarget, NormalFourPlateKeepsAlternateRadiusAndHeight)
{
  Target normal(2.0, 0.0, 0.2, 0.1);
  const auto plates = normal.armor_xyza_list();
  ASSERT_EQ(plates.size(), 4u);
  EXPECT_NEAR(plates[0][2], 0.0, 1e-12);
  EXPECT_NEAR(plates[1][2], 0.1, 1e-12);
  EXPECT_NEAR(plates[2][2], 0.0, 1e-12);
  EXPECT_NEAR(plates[3][2], 0.1, 1e-12);
}

TEST(OutpostTarget, NormalFourPlateLearnsAlternateRadiusAndHeight)
{
  OutpostConfig config;
  config.validate();
  constexpr double cx = 2.0;
  constexpr double cy = 0.0;
  constexpr double cz = 0.0;
  constexpr double r_primary = 0.2;
  constexpr double r_alt = 0.30;
  constexpr double z_alt = 0.04;
  Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
  Target target(
    make_normal_armor(0.0, cz, cx, cy, r_primary), std::chrono::steady_clock::now(), r_primary, 4,
    P0_dig, config, 0.18, 1);
  ASSERT_EQ(target.name, ArmorName::one);

  for (int i = 0; i < 8; ++i) {
    target.update(make_normal_armor(0.0, cz, cx, cy, r_primary));
  }
  target.update(make_normal_armor(CV_PI / 2.0, z_alt, cx, cy, r_alt));
  ASSERT_EQ(target.last_id, 1);

  const auto x = target.ekf_x();
  EXPECT_GT(x[9], 1e-3);
  EXPECT_GT(x[10], 1e-3);
  EXPECT_GT(std::abs(x[9] - x[10]), 1e-3);

  const auto plates = target.armor_xyza_list();
  ASSERT_EQ(plates.size(), 4u);
  EXPECT_NEAR(plate_xy_radius(plates[0], x), x[8], 1e-12);
  EXPECT_NEAR(plate_xy_radius(plates[2], x), x[8], 1e-12);
  EXPECT_NEAR(plate_xy_radius(plates[1], x), x[8] + x[9], 1e-12);
  EXPECT_NEAR(plate_xy_radius(plates[3], x), x[8] + x[9], 1e-12);
  EXPECT_GT(plate_xy_radius(plates[1], x), plate_xy_radius(plates[0], x));
  EXPECT_GT(plate_xy_radius(plates[3], x), plate_xy_radius(plates[2], x));

  // aim surface z follows the 1.5cm/frame anchor; tolerance covers its lag
  EXPECT_NEAR(plates[0][2], x[4], 1e-3);
  EXPECT_NEAR(plates[2][2], x[4], 1e-3);
  EXPECT_NEAR(plates[1][2], x[4] + x[10], 1e-3);
  EXPECT_NEAR(plates[3][2], x[4] + x[10], 1e-3);
}
}  // namespace auto_aim
