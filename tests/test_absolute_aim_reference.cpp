#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "solver.hpp"
#include "tracking/absolute_aim_reference.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "tracking/bridge_config.hpp"
#include "vision/detection_types.hpp"

namespace
{

constexpr int kBlueThreeNumId = 3;

auto_aim::AimPoint world_point(double yaw, double pitch)
{
  auto_aim::AimPoint point;
  point.valid = true;
  point.yaw = yaw;
  point.pitch = pitch;
  return point;
}

std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_absolute_aim_reference_" +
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

std::string bridge_yaml(const std::string & protocol)
{
  const bool absolute = protocol == "absolute_inertial_v3";
  return
    "serial:\n"
    "  protocol: " + protocol + "\n"
    "  require_quaternion: " + (absolute ? "true\n" : "false\n") +
    "  v3_control_enable: false\n"
    "pnp:\n"
    "  camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "  dist_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "  max_pnp_error: 5.0\n"
    "  use_detector_corners: true\n"
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  min_detect_count: 1\n"
    "  tracking_frame: " + (absolute ? "aim_world\n" : "gimbal\n") +
    "  enable_velocity_feedforward: false\n"
    "  enable_acceleration_feedforward: false\n";
}

sf2::vision::Detection2D detection_with_bbox_center(
  const auto_aim::Solver & solver, const cv::Point & bbox_center)
{
  // Keep the PnP corners (and therefore the world-frame AimPoint) fixed while
  // moving the independently consumed detector bbox through the bridge.
  const auto corners = solver.reproject_armor(
    Eigen::Vector3d{2.0, 0.35, 0.08}, 0.0, auto_aim::ArmorType::small,
    auto_aim::ArmorName::three);
  sf2::vision::Detection2D detection;
  detection.bbox = cv::Rect(bbox_center.x - 40, bbox_center.y - 16, 80, 32);
  detection.has_corners = true;
  for (std::size_t i = 0; i < detection.corners.size(); ++i) {
    detection.corners[i] = corners[i];
  }
  detection.confidence = 1.0F;
  detection.color_id = 0;
  detection.num_id = kBlueThreeNumId;
  return detection;
}

sf2::tracking::TrackResult lock_bridge(
  const std::string & config_path, const cv::Point & bbox_center)
{
  const auto flat_path = sf2::tracking::config::create_flattened_config(config_path, "");
  struct TempFlat
  {
    std::string path;
    ~TempFlat() { remove_if_exists(path); }
  } flat_guard{flat_path};

  auto_aim::Solver probe_solver(flat_path);
  probe_solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  const std::vector detections{detection_with_bbox_center(probe_solver, bbox_center)};

  sf2::tracking::AutoAimBridge bridge(config_path);
  bridge.set_absolute_reference_context(9, 123000, false);
  const cv::Mat frame(640, 640, CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();
  sf2::tracking::TrackResult result;
  for (int i = 0; i < 8; ++i) {
    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    result = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0, false);
    if (result.aim_valid) {
      return result;
    }
  }
  return result;
}

}  // namespace

TEST(AbsoluteAimReference, CenteredTargetKeepsItsNonzeroWorldAngleAndPitchSign)
{
  const auto point = world_point(0.40, 0.15);

  const auto ref = sf2::tracking::make_angle_only_reference(point, 9, 123000, true);

  EXPECT_TRUE(ref.control_enable);
  EXPECT_TRUE(ref.target_valid);
  EXPECT_TRUE(ref.fire_request);
  EXPECT_TRUE(ref.time_sync_valid);
  EXPECT_EQ(ref.pose_epoch, 9u);
  EXPECT_EQ(ref.reference_time_ec_us, 123000u);
  EXPECT_NEAR(ref.yaw_rad, 0.40, 1e-9);
  EXPECT_NE(ref.yaw_rad, 0.0);
  EXPECT_NEAR(ref.pitch_down_rad, -point.pitch, 1e-9);
  EXPECT_FALSE(ref.velocity_valid);
  EXPECT_FALSE(ref.acceleration_valid);
  EXPECT_DOUBLE_EQ(ref.yaw_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(ref.pitch_down_rate_rad_s, 0.0);
  EXPECT_DOUBLE_EQ(ref.yaw_acceleration_rad_s2, 0.0);
  EXPECT_DOUBLE_EQ(ref.pitch_down_acceleration_rad_s2, 0.0);
}

TEST(AbsoluteAimReference, V3BridgeIgnoresBboxCenterAndPublishesOnlyAbsoluteOutput)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml("absolute_inertial_v3"));
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto left_bbox = lock_bridge(yaml_path, {130, 180});
  const auto right_bbox = lock_bridge(yaml_path, {510, 440});

  ASSERT_TRUE(left_bbox.aim_valid);
  ASSERT_TRUE(right_bbox.aim_valid);
  ASSERT_FALSE(left_bbox.armors.empty());
  ASSERT_FALSE(right_bbox.armors.empty());
  EXPECT_NE(left_bbox.armors.front().box.x, right_bbox.armors.front().box.x);
  ASSERT_TRUE(left_bbox.absolute_reference.has_value());
  ASSERT_TRUE(right_bbox.absolute_reference.has_value());
  EXPECT_TRUE(left_bbox.absolute_reference->target_valid);
  EXPECT_TRUE(right_bbox.absolute_reference->target_valid);
  EXPECT_FALSE(left_bbox.legacy_command.has_target);
  EXPECT_FALSE(right_bbox.legacy_command.has_target);
  EXPECT_NE(left_bbox.absolute_reference->yaw_rad, 0.0);
  EXPECT_DOUBLE_EQ(
    left_bbox.absolute_reference->yaw_rad, right_bbox.absolute_reference->yaw_rad);
  EXPECT_DOUBLE_EQ(
    left_bbox.absolute_reference->pitch_down_rad,
    right_bbox.absolute_reference->pitch_down_rad);
}

TEST(AbsoluteAimReference, LegacyBridgePublishesOnlyRelativeOutput)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml("legacy_relative_v1"));
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto left_bbox = lock_bridge(yaml_path, {130, 180});
  const auto right_bbox = lock_bridge(yaml_path, {510, 440});

  ASSERT_TRUE(left_bbox.aim_valid);
  ASSERT_TRUE(right_bbox.aim_valid);
  EXPECT_TRUE(left_bbox.legacy_command.has_target);
  EXPECT_TRUE(right_bbox.legacy_command.has_target);
  EXPECT_FALSE(left_bbox.absolute_reference.has_value());
  EXPECT_FALSE(right_bbox.absolute_reference.has_value());
}

TEST(AbsoluteAimReference, NormalizesYawIntoProtocolDomain)
{
  const auto point = world_point(3.0 * std::acos(-1.0), 0.0);

  const auto ref = sf2::tracking::make_angle_only_reference(point, 1, 2, false);

  EXPECT_NEAR(ref.yaw_rad, std::acos(-1.0), 1e-12);
}
