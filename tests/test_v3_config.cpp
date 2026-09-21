#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include "tracking/bridge_config.hpp"

namespace
{
std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_v3_config_" +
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

std::string migration_yaml(
  const std::string & protocol, const std::string & tracking_frame,
  const bool v3_control_enable = false, const bool velocity_feedforward = false,
  const bool acceleration_feedforward = false)
{
  return
    "serial:\n"
    "  protocol: " + protocol + "\n"
    "  require_quaternion: true\n"
    "  v3_control_enable: " + (v3_control_enable ? "true" : "false") + "\n"
    "auto_aim:\n"
    "  tracking_frame: " + tracking_frame + "\n"
    "  enable_velocity_feedforward: " + (velocity_feedforward ? "true" : "false") + "\n"
    "  enable_acceleration_feedforward: " + (acceleration_feedforward ? "true" : "false") +
    "\n";
}

sf2::tracking::config::MigrationConfig load_config(
  const std::string & protocol, const std::string & tracking_frame,
  const bool v3_control_enable = false, const bool velocity_feedforward = false,
  const bool acceleration_feedforward = false)
{
  const auto path = write_temp_yaml(
    migration_yaml(
      protocol, tracking_frame, v3_control_enable, velocity_feedforward,
      acceleration_feedforward));
  try {
    const auto config = sf2::tracking::config::load_migration_config(path);
    remove_if_exists(path);
    return config;
  } catch (...) {
    remove_if_exists(path);
    throw;
  }
}
}  // namespace

TEST(V3MigrationConfig, AcceptsExplicitAbsoluteWorldAngleOnlyProfile)
{
  const auto config = load_config("absolute_inertial_v3", "aim_world");

  EXPECT_EQ(config.serial_protocol, sf2::tracking::config::SerialProtocol::absolute_inertial_v3);
  EXPECT_EQ(config.tracking_frame, sf2::tracking::config::TrackingFrame::aim_world);
  EXPECT_TRUE(config.require_quaternion);
  EXPECT_FALSE(config.v3_control_enable);
  EXPECT_FALSE(config.enable_velocity_feedforward);
  EXPECT_FALSE(config.enable_acceleration_feedforward);
}

TEST(V3MigrationConfig, AcceptsOnlyTheExplicitLegacyGimbalProfile)
{
  const auto config = load_config("legacy_relative_v1", "gimbal");

  EXPECT_EQ(config.serial_protocol, sf2::tracking::config::SerialProtocol::legacy_relative_v1);
  EXPECT_EQ(config.tracking_frame, sf2::tracking::config::TrackingFrame::gimbal);
}

TEST(V3MigrationConfig, RejectsContradictoryProtocolFramePairs)
{
  EXPECT_THROW(load_config("absolute_inertial_v3", "gimbal"), std::runtime_error);
  EXPECT_THROW(load_config("legacy_relative_v1", "aim_world"), std::runtime_error);

  try {
    static_cast<void>(load_config("absolute_inertial_v3", "gimbal"));
    FAIL() << "invalid v3 protocol/frame pair was accepted";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(
      error.what(), "absolute_inertial_v3 requires auto_aim.tracking_frame=aim_world");
  }
}

TEST(V3MigrationConfig, RejectsUnknownOrMissingMigrationFields)
{
  EXPECT_THROW(load_config("absolute_inertial_v9", "aim_world"), std::runtime_error);
  EXPECT_THROW(load_config("absolute_inertial_v3", "world"), std::runtime_error);

  const auto path = write_temp_yaml(
    "serial:\n"
    "  protocol: absolute_inertial_v3\n"
    "  v3_control_enable: false\n"
    "auto_aim:\n"
    "  tracking_frame: aim_world\n"
    "  enable_velocity_feedforward: false\n"
    "  enable_acceleration_feedforward: false\n");
  EXPECT_THROW(sf2::tracking::config::load_migration_config(path), std::runtime_error);
  remove_if_exists(path);
}

TEST(V3MigrationConfig, DoesNotAllowAccelerationBeforeVelocity)
{
  EXPECT_THROW(
    load_config("absolute_inertial_v3", "aim_world", false, false, true), std::runtime_error);
  EXPECT_NO_THROW(
    load_config("absolute_inertial_v3", "aim_world", false, true, true));
}

TEST(V3MigrationConfig, KeepsV3ControlAndDerivativesOutOfTheLegacyStrategy)
{
  EXPECT_THROW(
    load_config("legacy_relative_v1", "gimbal", true, false, false), std::runtime_error);
  EXPECT_THROW(
    load_config("legacy_relative_v1", "gimbal", false, true, false), std::runtime_error);
}

TEST(V3MigrationConfig, ProductionProfileIsSafeAngleOnlyV3WithoutLegacyServoControls)
{
  const auto profile_path =
    std::filesystem::path(__FILE__).parent_path().parent_path() / "configs/live_mer139_v3.yaml";
  const auto root = YAML::LoadFile(profile_path.string());
  const auto config = sf2::tracking::config::load_migration_config(root);

  EXPECT_EQ(config.serial_protocol, sf2::tracking::config::SerialProtocol::absolute_inertial_v3);
  EXPECT_EQ(config.tracking_frame, sf2::tracking::config::TrackingFrame::aim_world);
  EXPECT_TRUE(config.require_quaternion);
  EXPECT_FALSE(config.v3_control_enable);
  EXPECT_FALSE(config.enable_velocity_feedforward);
  EXPECT_FALSE(config.enable_acceleration_feedforward);
  EXPECT_TRUE(root["serial"]["require_quaternion"].as<bool>());

  EXPECT_FALSE(root["serial"]["tx_invert_yaw"]);
  EXPECT_FALSE(root["serial"]["tx_invert_pitch"]);
  EXPECT_FALSE(root["serial"]["uart_deadzone_yaw_deg"]);
  EXPECT_FALSE(root["serial"]["uart_deadzone_pitch_deg"]);
  EXPECT_FALSE(root["serial"]["uart_max_step_yaw_deg"]);
  EXPECT_FALSE(root["serial"]["uart_max_step_pitch_deg"]);
  EXPECT_FALSE(root["serial"]["pose_prefer_quaternion"]);
  EXPECT_FALSE(root["aim"]);
}
