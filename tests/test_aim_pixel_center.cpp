#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <list>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "armor.hpp"
#include "solver.hpp"
#include "tools/trajectory.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "tracking/bridge_config.hpp"
#include "tracking/polygon_utils.hpp"
#include "vision/detection_types.hpp"

namespace
{
using namespace std::chrono_literals;

constexpr float kImageWidth = 640.f;
constexpr float kImageHeight = 640.f;
constexpr int kBlueThreeNumId = 3;

auto_aim::Armor make_armor(
  cv::Point2f center, auto_aim::ArmorName name, auto_aim::ArmorType type)
{
  const float half_w = 30.f;
  const float half_h = 12.f;
  std::vector<cv::Point2f> keypoints{
    {center.x - half_w, center.y - half_h}, {center.x + half_w, center.y - half_h},
    {center.x + half_w, center.y + half_h}, {center.x - half_w, center.y + half_h}};
  auto_aim::Armor armor(kBlueThreeNumId, 1.0f, cv::Rect(0, 0, 640, 640), keypoints);
  armor.name = name;
  armor.type = type;
  return armor;
}

std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_aim_pixel_center_" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                     ".yaml");
  std::ofstream stream(path);
  stream << contents;
  return path.string();
}

void remove_if_exists(const std::string & path)
{
  if (!path.empty()) {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }
}

std::string bridge_yaml()
{
  return
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n";
}

std::string bridge_yaml_with_pitch_offset_deg(double offset_deg)
{
  return
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n"
    "  pitch_offset_deg: " +
    std::to_string(offset_deg) + "\n";
}

auto_aim::Armor make_reprojected_armor(
  const auto_aim::Solver & solver, const Eigen::Vector3d & xyz_in_world, double yaw)
{
  const auto points =
    solver.reproject_armor(xyz_in_world, yaw, auto_aim::ArmorType::small, auto_aim::ArmorName::three);
  const cv::Rect box = cv::boundingRect(points);
  auto_aim::Armor armor(9, 1.0f, box, points);
  armor.priority = auto_aim::ArmorPriority::first;
  return armor;
}

sf2::vision::Detection2D armor_to_detection(const auto_aim::Armor & armor)
{
  sf2::vision::Detection2D detection;
  detection.bbox = armor.box;
  detection.has_corners = true;
  for (int i = 0; i < 4; ++i) {
    detection.corners[static_cast<size_t>(i)] = armor.points[static_cast<size_t>(i)];
  }
  detection.confidence = 1.0f;
  detection.color_id = 0;
  detection.num_id = kBlueThreeNumId;
  return detection;
}

std::string bridge_yaml_with_pulse_pitch()
{
  return
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "aim:\n"
    "  pulse_modulation_enable: true\n"
    "  pulse_cmd_on_pitch_deg: 3.0\n"
    "  pulse_settle_band_pitch_deg: 0.1\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n";
}

std::string bridge_yaml_with_deadzone_compensated_tracking()
{
  return
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "aim:\n"
    "  pulse_modulation_enable: true\n"
    "  pulse_cmd_on_yaw_deg: 3.0\n"
    "  pulse_cmd_max_yaw_deg: 8.0\n"
    "  pulse_yaw_proportional_gain: 0.6\n"
    "  pulse_settle_band_yaw_deg: 0.4\n"
    "  pitch_pulse_mode: false\n"
    "  pitch_continuous_gain: 0.6\n"
    "  pitch_continuous_max_deg: 4.0\n"
    "  pulse_cmd_on_pitch_up_deg: 3.0\n"
    "  pulse_cmd_on_pitch_down_deg: 1.8\n"
    "  pulse_settle_band_pitch_deg: 0.4\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n";
}

std::string bridge_yaml_with_yaw_offset_deg(double offset_deg)
{
  return
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n"
    "  yaw_offset_deg: " +
    std::to_string(offset_deg) + "\n";
}

std::string bridge_yaml_with_relative_position_yaw_offset_deg(double offset_deg)
{
  return
    "serial:\n"
    "  yaw_control_mode: relative_position\n"
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n"
    "  yaw_offset_deg: " +
    std::to_string(offset_deg) + "\n";
}

}  // namespace

TEST(ChooseDetectionCenterNear, ReturnsNearestMatchingArmorCenter)
{
  std::list<auto_aim::Armor> armors{
    make_armor({100.f, 100.f}, auto_aim::ArmorName::three, auto_aim::ArmorType::small),
    make_armor({300.f, 260.f}, auto_aim::ArmorName::three, auto_aim::ArmorType::small)};

  const auto center = sf2::tracking::choose_detection_center_near(
    armors, auto_aim::ArmorName::three, auto_aim::ArmorType::small, cv::Point2f(280.f, 240.f));

  ASSERT_TRUE(center.has_value());
  EXPECT_EQ(center->x, 300);
  EXPECT_EQ(center->y, 260);
}

TEST(ChooseDetectionCenterNear, IgnoresArmorsWithDifferentNameOrType)
{
  std::list<auto_aim::Armor> armors{
    make_armor({100.f, 100.f}, auto_aim::ArmorName::two, auto_aim::ArmorType::small),
    make_armor({140.f, 120.f}, auto_aim::ArmorName::three, auto_aim::ArmorType::big)};

  const auto center = sf2::tracking::choose_detection_center_near(
    armors, auto_aim::ArmorName::three, auto_aim::ArmorType::small, cv::Point2f(100.f, 100.f));

  EXPECT_FALSE(center.has_value());
}

TEST(ChooseDetectionCenterNear, EmptyArmorListYieldsNullopt)
{
  const std::list<auto_aim::Armor> armors;
  const auto center = sf2::tracking::choose_detection_center_near(
    armors, auto_aim::ArmorName::three, auto_aim::ArmorType::small, cv::Point2f(0.f, 0.f));
  EXPECT_FALSE(center.has_value());
}

// Locked aim must command the detected (yellow) armor center, not the EKF
// reprojection (red) center: on the robot the red box can sit high while the
// true armor slides down, and a red-driven relative angle pitches the gimbal up
// in a runaway loop.
TEST(BridgeAimPixelCenter, LockedCommandLooksAtDetectedArmorCenter)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml());
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor =
    make_reprojected_armor(probe_solver, Eigen::Vector3d{2.0, 0.0, 0.0}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  std::optional<sf2::tracking::TrackResult> locked;
  for (int i = 0; i < 8; ++i) {
    // 用真实俯仰(真机 EC 工作区间 9~32°,取 20°);0° 不存在,
    // 且会触发俯仰软限位把目标推回窗口内,污染指令断言。
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0);
    if (result.legacy_command.has_target && result.aim_valid) {
      locked = std::move(result);
      break;
    }
  }
  ASSERT_TRUE(locked.has_value()) << "static target should lock and aim";

  const cv::Point2f detection_center = armor.center;
  const auto look = probe_solver.pixel_to_look_rad(detection_center.x, detection_center.y);
  constexpr double kPixelLookGain = 0.55;
  const double expected_yaw_deg = look.first * 180.0 / CV_PI * kPixelLookGain;
  // 弹道补偿开启后,TX 俯仰在检测中心 look(上正)上叠加超抬高角:
  // 靶(2,0,0)、云台 pitch 20° ⇒ 枪口系坐标 (2cos20°, 0, −2sin20°),
  // 用与生产同源的 Trajectory(ideal) 复算期望落差角;EKF 距离噪声放宽到 0.1°。
  const double gimbal_pitch_rad = 20.0 * CV_PI / 180.0;
  const double planar_d = 2.0 * std::cos(gimbal_pitch_rad);
  const double height = -2.0 * std::sin(gimbal_pitch_rad);
  const tools::Trajectory traj(23.0, planar_d, height);
  ASSERT_FALSE(traj.unsolvable);
  const double drop_rad = traj.pitch - std::atan2(height, planar_d);
  const double expected_pitch_deg =
    -(look.second + drop_rad) * 180.0 / CV_PI * kPixelLookGain;

  EXPECT_NEAR(locked->legacy_command.yaw_deg, expected_yaw_deg, 0.05);
  EXPECT_NEAR(locked->legacy_command.pitch_deg, expected_pitch_deg, 0.1);
  EXPECT_NEAR(locked->legacy_command.armor_x, detection_center.x, 1.5);
  EXPECT_NEAR(locked->legacy_command.armor_y, detection_center.y, 1.5);
}

// pitch_offset_deg 必须作用在像素闭环的伺服平衡点上:正=压低枪口。
// 2026-09-13 弹速 23→40 判别实验确认瞄高为静态恒定角偏差,该偏置是唯一
// 进入 TX 的修正通道;此测试锁死符号,防止后续重构再翻转约定。
TEST(BridgeAimPixelCenter, PositivePitchOffsetLowersAimCommand)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml_with_pitch_offset_deg(1.5));
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor =
    make_reprojected_armor(probe_solver, Eigen::Vector3d{2.0, 0.0, 0.0}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  std::optional<sf2::tracking::TrackResult> locked;
  for (int i = 0; i < 8; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0);
    if (result.legacy_command.has_target && result.aim_valid) {
      locked = std::move(result);
      break;
    }
  }
  ASSERT_TRUE(locked.has_value()) << "static target should lock and aim";

  const cv::Point2f detection_center = armor.center;
  const auto look = probe_solver.pixel_to_look_rad(detection_center.x, detection_center.y);
  constexpr double kPixelLookGain = 0.55;
  const double gimbal_pitch_rad = 20.0 * CV_PI / 180.0;
  const double planar_d = 2.0 * std::cos(gimbal_pitch_rad);
  const double height = -2.0 * std::sin(gimbal_pitch_rad);
  const tools::Trajectory traj(23.0, planar_d, height);
  ASSERT_FALSE(traj.unsolvable);
  const double drop_rad = traj.pitch - std::atan2(height, planar_d);
  const double offset_rad = 1.5 * CV_PI / 180.0;
  // 正偏置从 look pitch 中减去(上正),down-positive TX 指令变大 = 压低
  const double expected_pitch_deg =
    -(look.second + drop_rad - offset_rad) * 180.0 / CV_PI * kPixelLookGain;

  EXPECT_NEAR(locked->legacy_command.pitch_deg, expected_pitch_deg, 0.1);
  // 相对零偏置参照:指令应高出一截(gain 倍的单帧体现,平衡点平移全量 1.5°)
  const double zero_bias_deg = -(look.second + drop_rad) * 180.0 / CV_PI * kPixelLookGain;
  EXPECT_GT(locked->legacy_command.pitch_deg, zero_bias_deg);
  EXPECT_NEAR(
    locked->legacy_command.pitch_deg - zero_bias_deg, 1.5 * kPixelLookGain, 0.05);
}

// pitch 脉冲模式(aim.pulse_modulation_enable=true)必须发 ±pulse 幅的定幅脉冲:
// 2026-09-13 shake_trace 实测俯仰静摩擦死区 ≥1.9°,连续比例指令(≤1.5°)完全
// 不执行(pitch 反馈极差 0.00°);只有超过死区的定幅脉冲能让轴动起来。
// 此测试锁死"开启调制后 pitch 指令只能是 0 或 ±幅值",防止静默回落连续模式。
TEST(BridgeAimPixelCenter, PulseModePitchCommandsAreFixedMagnitude)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml_with_pulse_pitch());
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor =
    make_reprojected_armor(probe_solver, Eigen::Vector3d{2.0, 0.0, 0.0}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  bool saw_pulse = false;
  int locked_frames = 0;
  for (int i = 0; i < 12; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0);
    if (!result.legacy_command.has_target || !result.aim_valid) {
      continue;
    }
    ++locked_frames;
    const double pitch = result.legacy_command.pitch_deg;
    if (std::abs(pitch) > 1e-9) {
      // 定幅脉冲:非零即 ±3.0(允许浮点误差),不允许连续比例中间值
      EXPECT_NEAR(std::abs(pitch), 3.0, 0.01) << "pitch command " << pitch << " is not a fixed pulse";
      saw_pulse = true;
    }
  }
  ASSERT_GE(locked_frames, 3) << "static target should lock and aim";
  EXPECT_TRUE(saw_pulse) << "persistent pitch error (~1°) must trigger a >=deadzone pulse";
}

TEST(BridgeAimPixelCenter, YawDeadzoneCompensationPreservesErrorMagnitude)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml_with_deadzone_compensated_tracking());
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);

  const auto locked_yaw_for = [&](const Eigen::Vector3d & xyz) {
    const auto armor = make_reprojected_armor(probe_solver, xyz, 0.0);
    const auto detections = std::vector{armor_to_detection(armor)};
    sf2::tracking::AutoAimBridge bridge(yaml_path);
    const auto t0 = std::chrono::steady_clock::now();
    double peak_yaw = 0.0;
    bool locked = false;
    for (int i = 0; i < 12; ++i) {
      bridge.set_gimbal_euler_deg(0.0, 20.0);
      const auto result = bridge.process_frame(
        frame, detections, t0 + std::chrono::milliseconds(i * 10), 23.0);
      if (result.legacy_command.has_target && result.aim_valid) {
        peak_yaw = std::max(peak_yaw, std::abs(result.legacy_command.yaw_deg));
        locked = true;
      }
    }
    EXPECT_TRUE(locked);
    return peak_yaw;
  };

  const double near_yaw = locked_yaw_for(Eigen::Vector3d{2.0, 0.08, 0.0});
  const double far_yaw = locked_yaw_for(Eigen::Vector3d{2.0, 0.30, 0.0});

  EXPECT_GE(near_yaw, 3.0);
  EXPECT_GT(far_yaw, near_yaw + 1.0);
  EXPECT_LE(far_yaw, 8.0);
}

TEST(BridgeAimPixelCenter, ContinuousPitchUsesProportionalCorrectionWithoutBreakawayJump)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml_with_deadzone_compensated_tracking());
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor = make_reprojected_armor(
    probe_solver, Eigen::Vector3d{2.0, 0.0, -0.08}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};
  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  double pitch = 0.0;
  bool locked = false;
  for (int i = 0; i < 12; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    const auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 10), 23.0);
    if (result.legacy_command.has_target && result.aim_valid) {
      pitch = result.legacy_command.pitch_deg;
      locked = true;
    }
  }

  ASSERT_TRUE(locked);
  EXPECT_GT(std::abs(pitch), 0.05);
  EXPECT_LT(std::abs(pitch), 1.8);
}

TEST(BridgeAimPixelCenter, PersistentYawErrorUsesBoundedBursts)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml_with_deadzone_compensated_tracking());
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor =
    make_reprojected_armor(probe_solver, Eigen::Vector3d{2.0, 0.30, 0.0}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};
  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  std::vector<double> yaw_commands;
  for (int i = 0; i < 20; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    const auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 20), 23.0);
    if (result.legacy_command.has_target && result.aim_valid) {
      yaw_commands.push_back(result.legacy_command.yaw_deg);
    }
  }

  ASSERT_GE(yaw_commands.size(), 8u);
  int longest_nonzero_run = 0;
  int nonzero_run = 0;
  bool saw_nonzero = false;
  bool saw_zero_after_nonzero = false;
  for (const double yaw : yaw_commands) {
    if (std::abs(yaw) > 1e-9) {
      saw_nonzero = true;
      ++nonzero_run;
      longest_nonzero_run = std::max(longest_nonzero_run, nonzero_run);
    } else {
      saw_zero_after_nonzero = saw_zero_after_nonzero || saw_nonzero;
      nonzero_run = 0;
    }
  }
  EXPECT_TRUE(saw_nonzero);
  EXPECT_TRUE(saw_zero_after_nonzero);
  EXPECT_LE(longest_nonzero_run, 2);
}

// yaw_offset_deg 作用在像素闭环的 yaw 伺服平衡点上:正=瞄左(与 Aimer yaw_offset
// 同号)。打偏左→负值。锁死符号语义,防止后续重构翻转约定。
TEST(BridgeAimPixelCenter, PositiveYawOffsetAimsLeft)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml_with_yaw_offset_deg(1.0));
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor =
    make_reprojected_armor(probe_solver, Eigen::Vector3d{2.0, 0.0, 0.0}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  std::optional<sf2::tracking::TrackResult> locked;
  for (int i = 0; i < 8; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0);
    if (result.legacy_command.has_target && result.aim_valid) {
      locked = std::move(result);
      break;
    }
  }
  ASSERT_TRUE(locked.has_value()) << "static target should lock and aim";

  const cv::Point2f detection_center = armor.center;
  const auto look = probe_solver.pixel_to_look_rad(detection_center.x, detection_center.y);
  constexpr double kPixelLookGain = 0.55;
  const double offset_rad = 1.0 * CV_PI / 180.0;
  // look yaw 左正;正偏置加进 look → 指令更偏左(左正),平衡点整体左移
  const double expected_yaw_deg =
    (look.first + offset_rad) * 180.0 / CV_PI * kPixelLookGain;

  EXPECT_NEAR(locked->legacy_command.yaw_deg, expected_yaw_deg, 0.05);
  const double zero_bias_deg = look.first * 180.0 / CV_PI * kPixelLookGain;
  EXPECT_GT(locked->legacy_command.yaw_deg, zero_bias_deg);
  EXPECT_NEAR(
    locked->legacy_command.yaw_deg - zero_bias_deg, 1.0 * kPixelLookGain, 0.05);
}

TEST(BridgeAimPixelCenter, RelativePositionSendsFullCameraYawAngle)
{
  const auto yaml_path = write_temp_yaml(
    bridge_yaml_with_relative_position_yaw_offset_deg(1.0));
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto flat_path = sf2::tracking::config::create_flattened_config(yaml_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto armor =
    make_reprojected_armor(probe_solver, Eigen::Vector3d{2.0, 0.0, 0.0}, 0.0);
  const auto detections = std::vector{armor_to_detection(armor)};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(static_cast<int>(kImageHeight), static_cast<int>(kImageWidth), CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();

  std::optional<sf2::tracking::TrackResult> locked;
  for (int i = 0; i < 8; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 20.0);
    auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0);
    if (result.legacy_command.has_target && result.aim_valid) {
      locked = std::move(result);
      break;
    }
  }
  ASSERT_TRUE(locked.has_value()) << "static target should lock and aim";

  const auto look = probe_solver.pixel_to_look_rad(armor.center.x, armor.center.y);
  const double expected_yaw_deg = look.first * 180.0 / CV_PI + 1.0;
  EXPECT_NEAR(locked->legacy_command.yaw_deg, expected_yaw_deg, 0.05);
}
