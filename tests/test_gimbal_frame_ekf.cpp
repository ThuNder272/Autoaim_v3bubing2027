#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <list>
#include <string>

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "aimer.hpp"
#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{

std::string write_temp_yaml()
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_gimbal_ekf_" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                     ".yaml");
  std::ofstream stream(path);
  stream <<
    "camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "distort_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "max_pnp_error: 5.0\n"
    "R_gimbal2imubody: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
    "R_camera2gimbal: [0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0]\n"
    "t_camera2gimbal: [0.0, 0.0, 0.0]\n";
  return path.string();
}

TEST(GimbalFrameEkf, SolverFillsYpdInGimbalFromXyzInGimbal)
{
  const auto config_path = write_temp_yaml();
  Solver solver(config_path);
  solver.set_R_gimbal2world(tools::rotation_matrix(Eigen::Vector3d{0.2, 0.15, 0.0}));

  const Eigen::Vector3d xyz_gimbal{3.0, 0.1, 0.05};
  const auto points = solver.reproject_armor(
    tools::rotation_matrix(Eigen::Vector3d{0.2, 0.15, 0.0}) * xyz_gimbal, 0.0, ArmorType::small,
    ArmorName::three);
  Armor armor(9, 1.0f, cv::boundingRect(points), points);
  ASSERT_TRUE(solver.solve(armor));

  const Eigen::Vector3d expected = tools::xyz2ypd(armor.xyz_in_gimbal);
  EXPECT_NEAR(armor.ypd_in_gimbal[0], expected[0], 1e-9);
  EXPECT_NEAR(armor.ypd_in_gimbal[1], expected[1], 1e-9);
  EXPECT_NEAR(armor.ypd_in_gimbal[2], expected[2], 1e-9);
  EXPECT_GT((armor.ypd_in_world - armor.ypd_in_gimbal).norm(), 1e-4);

  std::error_code ec;
  std::filesystem::remove(config_path, ec);
}

Armor make_infantry_gimbal(const Eigen::Vector3d & xyz_gimbal, double yaw_gimbal)
{
  const std::vector<cv::Point2f> kps{{0.f, 0.f}, {20.f, 0.f}, {20.f, 10.f}, {0.f, 10.f}};
  Armor armor(9, 1.0f, cv::Rect(0, 0, 20, 10), kps);
  armor.xyz_in_gimbal = xyz_gimbal;
  armor.ypr_in_gimbal = {yaw_gimbal, 0.0, 0.0};
  armor.ypd_in_gimbal = tools::xyz2ypd(xyz_gimbal);
  armor.xyz_in_world = xyz_gimbal;
  armor.ypr_in_world = armor.ypr_in_gimbal;
  armor.ypd_in_world = armor.ypd_in_gimbal;
  armor.priority = ArmorPriority::first;
  return armor;
}

TEST(GimbalFrameEkf, EncoderNodDoesNotMoveGimbalZ)
{
  const Eigen::Vector3d xyz{3.0, 0.0, 0.05};
  auto armor = make_infantry_gimbal(xyz, 0.0);
  Eigen::VectorXd P0_dig{{1, 4, 1, 4, 1, 4, 0.4, 9, 1, 1, 1}};
  Target target(armor, std::chrono::steady_clock::now(), 0.2, 4, P0_dig, OutpostConfig{});
  const double z0 = target.ekf_x()[4];

  const auto t1 = std::chrono::steady_clock::now() + std::chrono::milliseconds(10);
  target.predict(t1);
  armor.xyz_in_world = tools::rotation_matrix(Eigen::Vector3d{0.0, 0.2, 0.0}) * xyz;
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.ypr_in_world = {0.0, 0.2, 0.0};
  target.update(armor);
  EXPECT_NEAR(target.ekf_x()[4], z0, 0.01);
}

TEST(GimbalFrameEkf, RealJumpMovesGimbalZ)
{
  const Eigen::Vector3d xyz{3.0, 0.0, 0.05};
  auto armor = make_infantry_gimbal(xyz, 0.0);
  Eigen::VectorXd P0_dig{{1, 4, 1, 4, 1, 4, 0.4, 9, 1, 1, 1}};
  Target target(armor, std::chrono::steady_clock::now(), 0.2, 4, P0_dig, OutpostConfig{});
  const double z0 = target.ekf_x()[4];

  armor.xyz_in_gimbal = {3.0, 0.0, 0.25};
  armor.ypd_in_gimbal = tools::xyz2ypd(armor.xyz_in_gimbal);
  armor.xyz_in_world = armor.xyz_in_gimbal;
  armor.ypd_in_world = armor.ypd_in_gimbal;
  const auto t1 = std::chrono::steady_clock::now() + std::chrono::milliseconds(10);
  target.predict(t1);
  target.update(armor);
  EXPECT_GT(target.ekf_x()[4], z0 + 0.05);
}

TEST(GimbalFrameEkf, GimbalReprojectIgnoresEncoderRotation)
{
  const auto config_path = write_temp_yaml();
  Solver solver(config_path);
  const Eigen::Vector3d xyz_g{2.0, 0.0, 0.0};
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto p0 = solver.reproject_armor_from_gimbal(xyz_g, 0.0, ArmorType::small, ArmorName::three);
  solver.set_R_gimbal2world(tools::rotation_matrix(Eigen::Vector3d{0.0, 0.25, 0.0}));
  const auto p1 = solver.reproject_armor_from_gimbal(xyz_g, 0.0, ArmorType::small, ArmorName::three);
  ASSERT_EQ(p0.size(), p1.size());
  for (size_t i = 0; i < p0.size(); ++i) {
    EXPECT_NEAR(p0[i].x, p1[i].x, 0.5);
    EXPECT_NEAR(p0[i].y, p1[i].y, 0.5);
  }
  const auto p_world = solver.reproject_armor(xyz_g, 0.0, ArmorType::small, ArmorName::three);
  EXPECT_GT(std::hypot(p_world[0].x - p0[0].x, p_world[0].y - p0[0].y), 5.0);
  std::error_code ec;
  std::filesystem::remove(config_path, ec);
}

TEST(GimbalFrameEkf, AbsoluteAimAddsGimbalFeedback)
{
  auto [yaw0, pitch0] =
    assemble_absolute_aim_deg(0.0, 0.0, 12.5, -3.0);
  EXPECT_NEAR(yaw0, 12.5, 1e-9);
  EXPECT_NEAR(pitch0, -3.0, 1e-9);

  auto [yaw1, pitch1] =
    assemble_absolute_aim_deg(2.0 * CV_PI / 180.0, 0.0, 12.5, -3.0);
  EXPECT_NEAR(yaw1, 14.5, 1e-6);
  EXPECT_NEAR(pitch1, -3.0, 1e-9);

  auto [yaw2, pitch2] =
    assemble_absolute_aim_deg(20.0 * CV_PI / 180.0, 0.0, 170.0, 0.0);
  EXPECT_NEAR(yaw2, -170.0, 1e-4);
}

TEST(GimbalFrameEkf, EncoderDownPitchSubtractsLook)
{
  // look_pitch is z-up (target below gun => negative). Encoder pitch+ is down.
  const double look_below = -10.0 * CV_PI / 180.0;
  const double look_above = 10.0 * CV_PI / 180.0;
  auto [_, pitch_below] = assemble_absolute_aim_deg(0.0, look_below, 0.0, 32.29);
  auto [__, pitch_above] = assemble_absolute_aim_deg(0.0, look_above, 0.0, 32.29);
  EXPECT_NEAR(pitch_below, 42.29, 1e-4);
  EXPECT_NEAR(pitch_above, 22.29, 1e-4);
}

TEST(GimbalFrameEkf, PixelBelowCenterIncreasesEncoderPitch)
{
  const auto config_path = write_temp_yaml();
  Solver solver(config_path);
  const auto look = solver.pixel_to_look_rad(320.0, 640.0);
  EXPECT_LT(look.second, -0.2);
  const auto abs_aim = assemble_absolute_aim_deg(look.first, look.second, 0.0, 32.29);
  EXPECT_GT(abs_aim.second, 44.0);
  std::error_code ec;
  std::filesystem::remove(config_path, ec);
}

TEST(GimbalFrameEkf, PixelBottomLeftSendsRelativeLookNotFeedback)
{
  const auto config_path = write_temp_yaml();
  Solver solver(config_path);
  const auto look = solver.pixel_to_look_rad(80.0, 560.0);
  const auto command = look_to_relative_command_deg(look.first, look.second);
  EXPECT_GT(command.first, 8.0);
  EXPECT_GT(command.second, 8.0);
  EXPECT_LT(command.first, 25.0);
  EXPECT_LT(command.second, 25.0);
  std::error_code ec;
  std::filesystem::remove(config_path, ec);
}

std::string write_aimer_yaml()
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_gimbal_aimer_" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                     ".yaml");
  std::ofstream stream(path);
  stream <<
    "yaw_offset: 0.0\n"
    "pitch_offset: 0.0\n"
    "comming_angle: 60.0\n"
    "leaving_angle: 30.0\n"
    "high_speed_delay_time: 0.0\n"
    "low_speed_delay_time: 0.0\n"
    "decision_speed: 2.0\n";
  return path.string();
}

TEST(GimbalFrameEkf, TargetAboveGunProducesPositiveLookPitch)
{
  const auto config_path = write_aimer_yaml();
  Aimer aimer(config_path);
  auto armor = make_infantry_gimbal(Eigen::Vector3d{2.0, 0.0, 0.5}, 0.0);
  Eigen::VectorXd P0_dig{{1, 4, 1, 4, 1, 4, 0.4, 9, 1, 1, 1}};
  Target target(armor, std::chrono::steady_clock::now(), 0.2, 4, P0_dig, OutpostConfig{});
  std::list<Target> targets{target};
  const auto command = aimer.aim(targets, std::chrono::steady_clock::now(), 23.0, false);
  ASSERT_TRUE(command.control);
  EXPECT_GT(command.pitch, 0.1);
  const auto abs_aim = assemble_absolute_aim_deg(command.yaw, command.pitch, 0.0, 13.3);
  EXPECT_LT(abs_aim.second, 13.3);
  std::error_code ec;
  std::filesystem::remove(config_path, ec);
}

TEST(GimbalFrameEkf, MediaClockSkewIsNotTreatedAsPipelineLatency)
{
  const auto now = std::chrono::steady_clock::now();
  const auto frame_ts = now - std::chrono::milliseconds(400);
  const double dt = Aimer::catch_up_horizon_s(frame_ts, now, true, 0.0);
  EXPECT_GE(dt, 0.0);
  EXPECT_LE(dt, 0.05);
}

TEST(GimbalFrameEkf, NonSpinRankingPrioritizesCurrentlyObservedArmor)
{
  // The observed plate may have fallen outside the model's face-angle gate
  // after a false slot switch. It still has to be restored as phase anchor.
  const auto ranked = prioritize_observed_armor_id({1, 2}, 0);
  ASSERT_EQ(ranked.size(), 3u);
  EXPECT_EQ(ranked[0], 0);
  EXPECT_EQ(ranked[1], 1);
  EXPECT_EQ(ranked[2], 2);
}

namespace
{
Eigen::Matrix3d gimbal_yaw_R(double yaw_deg)
{
  return tools::rotation_matrix(Eigen::Vector3d{yaw_deg * CV_PI / 180.0, 0.0, 0.0});
}

// 实车现象(录像 2026-09-08):云台匀速旋转追静止靶时,红框(EKF 重投影)逐渐
// 落后黄框直至分离 25% 画宽,瞄准指令恒定 2.51° 不衰减,最终 Target diverged。
// 根因:云台系状态在 predict 里不随云台自身旋转搬运,静止目标的相对运动被
// CV 过程模型学成目标速度。
Target build_static_target(const Eigen::Vector3d & xyz_world)
{
  auto armor = make_infantry_gimbal(xyz_world, 0.0);
  Eigen::VectorXd P0_dig{{1, 4, 1, 4, 1, 4, 0.4, 9, 1, 1, 1}};
  return Target(armor, std::chrono::steady_clock::now(), 0.2, 4, P0_dig, OutpostConfig{});
}
}  // namespace

TEST(GimbalFrameEkf, SlewCompensationKeepsStaticTargetVelocityZero)
{
  const Eigen::Vector3d xyz_world{3.0, 0.0, 0.05};
  auto target = build_static_target(xyz_world);

  // 云台以 1°/帧(25ms) 匀速扫视,目标世界静止,共 30 帧。
  const double step_deg = 1.0;
  const int frames = 30;
  auto t = std::chrono::steady_clock::now();
  for (int i = 1; i <= frames; ++i) {
    const Eigen::Matrix3d R_prev = gimbal_yaw_R(step_deg * (i - 1));
    const Eigen::Matrix3d R_now = gimbal_yaw_R(step_deg * i);
    const double dpsi = step_deg * CV_PI / 180.0;
    t += std::chrono::milliseconds(25);
    target.predict(t, dpsi, R_now.inverse() * R_prev);

    auto armor = make_infantry_gimbal(
      R_now.inverse() * xyz_world, -step_deg * i * CV_PI / 180.0);
    target.update(armor);
  }

  const auto x = target.ekf_x();
  EXPECT_LT(std::hypot(x[1], x[3]), 0.5);
  const double bearing = std::atan2(x[2], x[0]);
  EXPECT_NEAR(bearing, -30.0 * CV_PI / 180.0, 3.0 * CV_PI / 180.0);
  // 状态是旋转圆心,装甲板位置由圆心 + 半径偏移给出;检查最近槽位的装甲距离。
  const auto armors_xyza = target.armor_xyza_list();
  ASSERT_FALSE(armors_xyza.empty());
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto & xyza : armors_xyza) {
    nearest = std::min(nearest, xyza.head(3).norm());
  }
  EXPECT_NEAR(nearest, 3.0, 0.2);
}

TEST(GimbalFrameEkf, SlewCompensationShiftsArmorYawState)
{
  const Eigen::Vector3d xyz_world{3.0, 0.0, 0.05};
  auto target = build_static_target(xyz_world);
  const double yaw_before = target.ekf_x()[6];

  const Eigen::Matrix3d R_prev = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R_now = gimbal_yaw_R(10.0);
  target.predict(
    std::chrono::steady_clock::now() + std::chrono::milliseconds(25), 10.0 * CV_PI / 180.0,
    R_now.inverse() * R_prev);

  EXPECT_NEAR(tools::limit_rad(target.ekf_x()[6] - (yaw_before - 10.0 * CV_PI / 180.0)), 0.0, 1e-6);
}

}  // namespace
}  // namespace auto_aim
