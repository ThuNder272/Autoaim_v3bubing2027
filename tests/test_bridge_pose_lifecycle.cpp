#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "solver.hpp"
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

std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_bridge_pose_" +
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
    "serial:\n"
    "  protocol: absolute_inertial_v3_lite_v1\n"
    "  control_enable: false\n"
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n"
    "  tracking_frame: aim_world\n"
    "  enable_velocity_feedforward: false\n"
    "  enable_acceleration_feedforward: false\n";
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

}  // namespace

TEST(BridgePoseLifecycle, SecondFrameWithoutPoseDoesNotSendAim)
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

  bool saw_posed_aim = false;
  for (int i = 0; i < 8; ++i) {
    bridge.set_gimbal_euler_deg(0.0, 0.0);
    const auto result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0);
    if (result.aim_valid && result.absolute_reference.has_value()) {
      saw_posed_aim = true;
      break;
    }
  }
  ASSERT_TRUE(saw_posed_aim) << "posed frames should eventually produce a valid aim command";

  const auto without_pose = bridge.process_frame(
    frame, detections, t0 + 50ms, 23.0);
  EXPECT_FALSE(without_pose.absolute_reference.has_value());
  EXPECT_FALSE(without_pose.aim_valid);
  EXPECT_EQ(without_pose.aim_block_reason, "no_gimbal_pose");
}

TEST(BridgePoseLifecycle, EpochChangeDropsOldWorldTargetAndReacquiresInNewBasis)
{
  const auto path = write_temp_yaml(bridge_yaml() + "  tracking_frame: aim_world\n"
    "  enable_velocity_feedforward: false\n  enable_acceleration_feedforward: false\n" +
    "serial:\n  protocol: absolute_inertial_v3_lite_v1\n  control_enable: false\n");
  const auto flat = sf2::tracking::config::create_flattened_config(path, "");
  auto_aim::Solver solver(flat);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto detections = std::vector{armor_to_detection(
    make_reprojected_armor(solver, {2.0, 0.0, 0.0}, 0.0))};
  sf2::tracking::AutoAimBridge bridge(path);
  const cv::Mat frame(640, 640, CV_8UC3);
  const auto start = std::chrono::steady_clock::now();
  sf2::tracking::TrackResult result;
  for (int i = 0; i < 12; ++i) {
    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(7, 100000 + i * 10000, false, true);
    result = bridge.process_frame(frame, detections, start + i * 10ms, 23.0);
  }
  ASSERT_TRUE(result.absolute_reference);
  // The same barrel is now +90 degrees in the new world basis. No observation
  // arrived yet: the old EKF and reusable selection must not become epoch 8.
  const auto rotation = Eigen::AngleAxisd(CV_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  bridge.set_gimbal_rotation(rotation);
  bridge.set_absolute_reference_context(8, 220000, false, true);
  result = bridge.process_frame(frame, {}, start + 120ms, 23.0);
  EXPECT_TRUE(result.targets.empty());
  EXPECT_FALSE(result.absolute_reference);
  EXPECT_FALSE(result.preview_available);
  for (int i = 13; i < 25; ++i) {
    bridge.set_gimbal_rotation(rotation);
    bridge.set_absolute_reference_context(8, 100000 + i * 10000, false, true);
    result = bridge.process_frame(frame, detections, start + i * 10ms, 23.0);
  }
  ASSERT_TRUE(result.absolute_reference) << result.aim_block_reason << " " << result.tracker_state;
  EXPECT_EQ(result.absolute_reference->pose_epoch, 8);
  EXPECT_NEAR(result.absolute_reference->yaw_rad, CV_PI / 2, 0.05);
  // Explicit same-world continuity expiry must clear candidates as thoroughly
  // as an epoch change, while preserving the real epoch for later observations.
  bridge.reset_tracking();
  bridge.set_gimbal_rotation(rotation);
  bridge.set_absolute_reference_context(8, 350000, false, true);
  result = bridge.process_frame(frame, {}, start + 250ms, 23.0);
  EXPECT_TRUE(result.targets.empty());
  EXPECT_FALSE(result.absolute_reference);
  EXPECT_FALSE(result.preview_available);
  remove_if_exists(flat);
  remove_if_exists(path);
}

namespace
{
auto_aim::Armor make_detection_armor(
  auto_aim::ArmorName name, auto_aim::ArmorType type, const cv::Point2f & center)
{
  const std::vector<cv::Point2f> kps{
    {center.x - 10.f, center.y - 5.f}, {center.x + 10.f, center.y - 5.f},
    {center.x + 10.f, center.y + 5.f}, {center.x - 10.f, center.y + 5.f}};
  auto_aim::Armor armor(0, 1, 1.0f, cv::boundingRect(kps), kps);
  armor.name = name;
  armor.type = type;
  return armor;
}
}  // namespace

// 短暂丢检出的窗口内应继续下发 EKF 预测瞄准（不许开火），超窗才真正丢目标。
TEST(BridgePoseLifecycle, TempLostKeepsPredictedAimWithoutFireUntilBudgetExpires)
{
  const auto path = write_temp_yaml(
    bridge_yaml() +
    "  max_temp_lost_count: 4\n"
    "  derivative_max_rate_rad_s: 100.0\n"
    "  derivative_max_acceleration_rad_s2: 10000.0\n");
  struct TempPath
  {
    std::string path;
    ~TempPath() { remove_if_exists(path); }
  } path_guard{path};
  const auto flat = sf2::tracking::config::create_flattened_config(path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat};

  auto_aim::Solver solver(flat);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const auto detections = std::vector{armor_to_detection(
    make_reprojected_armor(solver, {2.0, 0.0, 0.0}, 0.0))};
  sf2::tracking::AutoAimBridge bridge(path);
  const cv::Mat frame(640, 640, CV_8UC3);
  const auto start = std::chrono::steady_clock::now();

  const auto step = [&bridge, &frame](const std::vector<sf2::vision::Detection2D> & dets,
                       std::chrono::steady_clock::time_point t) {
    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(7, 100000, true, true);
    return bridge.process_frame(frame, dets, t, 23.0, false);
  };

  sf2::tracking::TrackResult result;
  for (int i = 0; i < 12; ++i) {
    result = step(detections, start + i * 10ms);
  }
  ASSERT_TRUE(result.absolute_reference) << result.aim_block_reason;
  ASSERT_EQ(result.tracker_state, "tracking");
  EXPECT_EQ(result.aim_source, "current");
  ASSERT_TRUE(result.absolute_reference->fire_request)
    << "observed aim with fire request context should carry fire through";

  int predicted_frames = 0;
  for (int i = 0; i < 4; ++i) {
    result = step({}, start + (12 + i) * 10ms);
    EXPECT_EQ(result.tracker_state, "temp_lost");
    ASSERT_TRUE(result.absolute_reference)
      << "temp_lost frame " << i << " lost the predicted aim: " << result.aim_block_reason;
    EXPECT_EQ(result.aim_source, "predicted");
    EXPECT_FALSE(result.absolute_reference->fire_request)
      << "predicted (unobserved) aim must never carry fire";
    ++predicted_frames;
  }
  EXPECT_EQ(predicted_frames, 4);

  result = step({}, start + 170ms);
  EXPECT_EQ(result.tracker_state, "lost") << "temp_lost budget (4) must bound the hold";
  EXPECT_FALSE(result.absolute_reference);
  EXPECT_TRUE(result.targets.empty());

  for (int i = 18; i < 24; ++i) {
    result = step(detections, start + i * 10ms);
  }
  ASSERT_TRUE(result.absolute_reference) << result.aim_block_reason;
  EXPECT_EQ(result.tracker_state, "tracking");
  EXPECT_EQ(result.aim_source, "current");
  EXPECT_TRUE(result.absolute_reference->fire_request);
  remove_if_exists(flat);
  remove_if_exists(path);
}

// 瞄准伺服点必须检测优先:name+type 精确匹配 → 仅 name 匹配 → 任意最近检测,
// 三级回退之后才允许落到 EKF 预测(红框)。否则预测滞后时指令会追幽灵点。
TEST(DetectionCenterTrusting, FallsBackThroughPriorityLevels)
{
  const cv::Point2f seed(320.f, 320.f);

  {
    const std::list<auto_aim::Armor> armors{
      make_detection_armor(auto_aim::ArmorName::three, auto_aim::ArmorType::small, {310.f, 315.f}),
      make_detection_armor(auto_aim::ArmorName::four, auto_aim::ArmorType::small, {300.f, 300.f}),
      make_detection_armor(auto_aim::ArmorName::four, auto_aim::ArmorType::big, {280.f, 280.f}),
    };
    const auto got = sf2::tracking::choose_detection_center_trusting(
      armors, auto_aim::ArmorName::four, auto_aim::ArmorType::small, seed);
    ASSERT_TRUE(got.has_value());
    EXPECT_NEAR(got->x, 300, 1);
    EXPECT_NEAR(got->y, 300, 1);
  }

  {
    const std::list<auto_aim::Armor> armors{
      make_detection_armor(auto_aim::ArmorName::four, auto_aim::ArmorType::big, {330.f, 325.f}),
      make_detection_armor(auto_aim::ArmorName::three, auto_aim::ArmorType::small, {340.f, 340.f}),
    };
    const auto got = sf2::tracking::choose_detection_center_trusting(
      armors, auto_aim::ArmorName::four, auto_aim::ArmorType::small, seed);
    ASSERT_TRUE(got.has_value());
    EXPECT_NEAR(got->x, 330, 1);
  }

  {
    const std::list<auto_aim::Armor> armors{
      make_detection_armor(auto_aim::ArmorName::three, auto_aim::ArmorType::small, {350.f, 350.f}),
      make_detection_armor(auto_aim::ArmorName::sentry, auto_aim::ArmorType::small, {335.f, 330.f}),
    };
    const auto got = sf2::tracking::choose_detection_center_trusting(
      armors, auto_aim::ArmorName::four, auto_aim::ArmorType::small, seed);
    ASSERT_TRUE(got.has_value());
    EXPECT_NEAR(got->x, 335, 1);
  }

  {
    const std::list<auto_aim::Armor> armors;
    const auto got = sf2::tracking::choose_detection_center_trusting(
      armors, auto_aim::ArmorName::four, auto_aim::ArmorType::small, seed);
    EXPECT_FALSE(got.has_value());
  }
}
