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

namespace sf2
{
namespace tracking
{

struct LegacyServoState
{
  double yaw_delta_ema;
  int pulse_last_on_sign;
  int pulse_out_run;
  int pulse_zero_run;
  double pitch_delta_ema;
  int pitch_pulse_last_on_sign;
  int pitch_pulse_out_run;
  int pitch_pulse_zero_run;
};

class AutoAimBridgeTestPeer
{
public:
  static LegacyServoState legacy_servo_state(const AutoAimBridge & bridge)
  {
    return {
      bridge.yaw_delta_ema_,
      bridge.pulse_last_on_sign_,
      bridge.pulse_out_run_,
      bridge.pulse_zero_run_,
      bridge.pitch_delta_ema_,
      bridge.pitch_pulse_last_on_sign_,
      bridge.pitch_pulse_out_run_,
      bridge.pitch_pulse_zero_run_};
  }

  static void set_legacy_servo_state(
    AutoAimBridge & bridge, const LegacyServoState & state)
  {
    bridge.yaw_delta_ema_ = state.yaw_delta_ema;
    bridge.pulse_last_on_sign_ = state.pulse_last_on_sign;
    bridge.pulse_out_run_ = state.pulse_out_run;
    bridge.pulse_zero_run_ = state.pulse_zero_run;
    bridge.pitch_delta_ema_ = state.pitch_delta_ema;
    bridge.pitch_pulse_last_on_sign_ = state.pitch_pulse_last_on_sign;
    bridge.pitch_pulse_out_run_ = state.pitch_pulse_out_run;
    bridge.pitch_pulse_zero_run_ = state.pitch_pulse_zero_run;
  }
};

}  // namespace tracking
}  // namespace sf2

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
    "aim:\n"
    "  pulse_modulation_enable: true\n"
    "  pulse_settle_band_yaw_deg: 0.1\n"
    "  pulse_settle_band_pitch_deg: 0.1\n"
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
  // Deterministic PnP corners make the integration lock repeatable.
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

void expect_legacy_servo_state(
  const sf2::tracking::LegacyServoState & actual,
  const sf2::tracking::LegacyServoState & expected)
{
  EXPECT_DOUBLE_EQ(actual.yaw_delta_ema, expected.yaw_delta_ema);
  EXPECT_EQ(actual.pulse_last_on_sign, expected.pulse_last_on_sign);
  EXPECT_EQ(actual.pulse_out_run, expected.pulse_out_run);
  EXPECT_EQ(actual.pulse_zero_run, expected.pulse_zero_run);
  EXPECT_DOUBLE_EQ(actual.pitch_delta_ema, expected.pitch_delta_ema);
  EXPECT_EQ(actual.pitch_pulse_last_on_sign, expected.pitch_pulse_last_on_sign);
  EXPECT_EQ(actual.pitch_pulse_out_run, expected.pitch_pulse_out_run);
  EXPECT_EQ(actual.pitch_pulse_zero_run, expected.pitch_pulse_zero_run);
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

TEST(AbsoluteAimReference, V3ProcessFrameDoesNotExecuteLegacyPixelServo)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml("absolute_inertial_v3"));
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
  const std::vector detections{
    detection_with_bbox_center(probe_solver, {320, 320})};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  bridge.set_absolute_reference_context(9, 123000, false);
  const cv::Mat frame(640, 640, CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();
  sf2::tracking::TrackResult locked;
  for (int i = 0; i < 8 && !locked.aim_valid; ++i) {
    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    locked = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0, false);
  }
  ASSERT_TRUE(locked.aim_valid);
  ASSERT_TRUE(locked.absolute_reference.has_value());
  EXPECT_FALSE(locked.legacy_command.has_target);

  const sf2::tracking::LegacyServoState sentinel{
    37.25, 0, 0, 100, -29.5, 0, 0, 100};
  sf2::tracking::AutoAimBridgeTestPeer::set_legacy_servo_state(bridge, sentinel);

  bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
  const auto next = bridge.process_frame(
    frame, detections, t0 + std::chrono::milliseconds(50), 23.0, false);

  ASSERT_TRUE(next.aim_valid);
  ASSERT_TRUE(next.absolute_reference.has_value());
  EXPECT_TRUE(next.absolute_reference->target_valid);
  EXPECT_FALSE(next.legacy_command.has_target);
  EXPECT_NE(next.absolute_reference->yaw_rad, 0.0);
  expect_legacy_servo_state(
    sf2::tracking::AutoAimBridgeTestPeer::legacy_servo_state(bridge), sentinel);
}

TEST(AbsoluteAimReference, LegacyBridgePublishesOnlyRelativeOutput)
{
  const auto yaml_path = write_temp_yaml(bridge_yaml("legacy_relative_v1"));
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  const auto result = lock_bridge(yaml_path, {320, 320});

  ASSERT_TRUE(result.aim_valid);
  EXPECT_TRUE(result.legacy_command.has_target);
  EXPECT_FALSE(result.absolute_reference.has_value());
}

TEST(AbsoluteAimReference, NormalizesYawIntoProtocolDomain)
{
  const auto point = world_point(3.0 * std::acos(-1.0), 0.0);

  const auto ref = sf2::tracking::make_angle_only_reference(point, 1, 2, false);

  EXPECT_NEAR(ref.yaw_rad, std::acos(-1.0), 1e-12);
}

TEST(AbsoluteAimReference, BridgePublishesSelectedTrajectoryAndClearsItOnSyncOrTargetLoss)
{
  auto yaml = bridge_yaml("absolute_inertial_v3");
  const auto velocity_key = yaml.find("enable_velocity_feedforward: false");
  ASSERT_NE(velocity_key, std::string::npos);
  yaml.replace(velocity_key, std::string("enable_velocity_feedforward: false").size(),
               "enable_velocity_feedforward: true");
  yaml += "  derivative_max_rate_rad_s: 100\n"
          "  derivative_max_acceleration_rad_s2: 10000\n"
          "  derivative_filter_cutoff_hz: 10\n";
  const auto yaml_path = write_temp_yaml(yaml);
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
  const std::vector detections{detection_with_bbox_center(probe_solver, {320, 320})};

  sf2::tracking::AutoAimBridge bridge(yaml_path);
  const cv::Mat frame(640, 640, CV_8UC3);
  const auto t0 = std::chrono::steady_clock::now();
  sf2::tracking::TrackResult locked;
  auto locked_frame_time = t0;
  for (int i = 0; i < 8 && !locked.aim_valid; ++i) {
    bridge.set_absolute_reference_context(9, 123000, true, true);
    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    locked_frame_time = t0 + std::chrono::milliseconds(i * 5);
    locked = bridge.process_frame(
      frame, detections, locked_frame_time, 23.0, false);
  }
  ASSERT_TRUE(locked.aim_valid);
  ASSERT_TRUE(locked.absolute_reference.has_value());
  ASSERT_TRUE(locked.absolute_reference_vision_time_us.has_value());
  ASSERT_TRUE(locked.absolute_aim_point.has_value());
  EXPECT_EQ(locked.absolute_aim_point->armor_id, locked.aim_command_armor_id);
  EXPECT_NEAR(-locked.absolute_aim_point->pitch,
              locked.absolute_reference->pitch_down_rad, 1e-9);
  const auto expected_vision_time = static_cast<std::uint32_t>(
    std::chrono::duration_cast<std::chrono::microseconds>(
      (locked_frame_time + std::chrono::milliseconds(5)).time_since_epoch()).count());
  EXPECT_EQ(*locked.absolute_reference_vision_time_us, expected_vision_time);
  EXPECT_EQ(locked.absolute_reference->reference_time_ec_us, 128000u);
  EXPECT_TRUE(locked.absolute_reference->velocity_valid);
  EXPECT_FALSE(locked.absolute_reference->acceleration_valid);

  bridge.set_absolute_reference_context(9, 123010, true, false);
  bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
  const auto no_sync = bridge.process_frame(
    frame, detections, t0 + std::chrono::milliseconds(40), 23.0, false);
  ASSERT_TRUE(no_sync.absolute_reference.has_value());
  EXPECT_FALSE(no_sync.absolute_reference->velocity_valid);
  EXPECT_FALSE(no_sync.absolute_reference->fire_request);

  bridge.set_absolute_reference_context(10, 123020, false, true);
  bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
  auto new_epoch = bridge.process_frame(
    frame, detections, t0 + std::chrono::milliseconds(45), 23.0, false);
  // A new basis starts a new detection/confirmation lifecycle.
  EXPECT_FALSE(new_epoch.absolute_reference);
  for (int i = 10; i < 18 && !new_epoch.absolute_reference; ++i) {
    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    new_epoch = bridge.process_frame(
      frame, detections, t0 + std::chrono::milliseconds(i * 5), 23.0, false);
  }
  ASSERT_TRUE(new_epoch.absolute_reference.has_value());
  EXPECT_EQ(new_epoch.absolute_reference->pose_epoch, 10u);
  EXPECT_TRUE(new_epoch.absolute_reference->velocity_valid);

  bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
  const auto lost = bridge.process_frame(
    frame, {}, t0 + std::chrono::milliseconds(200), 23.0, false);
  EXPECT_FALSE(lost.absolute_reference.has_value());
  EXPECT_FALSE(lost.absolute_aim_point.has_value());
  EXPECT_FALSE(lost.aim_valid);
}
