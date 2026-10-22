#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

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
  const bool acceleration_feedforward = false, const bool require_quaternion = true,
  const std::string & omitted_field = "")
{
  std::string yaml = "serial:\n";
  const auto add_field = [&yaml, &omitted_field](
                           const std::string & field, const std::string & key,
                           const std::string & value) {
      if (omitted_field != field) {
        yaml += "  " + key + ": " + value + "\n";
      }
    };
  add_field("serial.protocol", "protocol", protocol);
  add_field(
    "serial.control_enable", "control_enable",
    v3_control_enable ? "true" : "false");
  yaml += "auto_aim:\n";
  add_field("auto_aim.tracking_frame", "tracking_frame", tracking_frame);
  add_field(
    "auto_aim.enable_velocity_feedforward", "enable_velocity_feedforward",
    velocity_feedforward ? "true" : "false");
  add_field(
    "auto_aim.enable_acceleration_feedforward", "enable_acceleration_feedforward",
    acceleration_feedforward ? "true" : "false");
  return yaml;
}

sf2::tracking::config::MigrationConfig load_config(
  const std::string & protocol, const std::string & tracking_frame,
  const bool v3_control_enable = false, const bool velocity_feedforward = false,
  const bool acceleration_feedforward = false, const bool require_quaternion = true,
  const std::string & omitted_field = "")
{
  const auto path = write_temp_yaml(
    migration_yaml(
      protocol, tracking_frame, v3_control_enable, velocity_feedforward,
      acceleration_feedforward, require_quaternion, omitted_field));
  try {
    const auto config = sf2::tracking::config::load_migration_config(path);
    remove_if_exists(path);
    return config;
  } catch (...) {
    remove_if_exists(path);
    throw;
  }
}

void expect_config_error(const std::string & yaml, const std::string & expected_error)
{
  const auto path = write_temp_yaml(yaml);
  try {
    static_cast<void>(sf2::tracking::config::load_migration_config(path));
    remove_if_exists(path);
    FAIL() << "invalid migration configuration was accepted";
  } catch (const std::runtime_error & error) {
    remove_if_exists(path);
    EXPECT_EQ(error.what(), expected_error);
  } catch (const std::exception & error) {
    remove_if_exists(path);
    FAIL() << "expected runtime_error, got: " << error.what();
  }
}
}  // namespace

TEST(V3MigrationConfig, AcceptsExplicitAbsoluteWorldAngleOnlyProfile)
{
  const auto config = load_config("absolute_inertial_v3_lite_v1", "aim_world");

  EXPECT_EQ(
    config.serial_protocol,
    sf2::tracking::config::SerialProtocol::absolute_inertial_v3_lite_v1);
  EXPECT_EQ(config.tracking_frame, sf2::tracking::config::TrackingFrame::aim_world);
  EXPECT_TRUE(config.require_quaternion);
  EXPECT_FALSE(config.v3_control_enable);
  EXPECT_FALSE(config.enable_velocity_feedforward);
  EXPECT_FALSE(config.enable_acceleration_feedforward);
}

TEST(V3MigrationConfig, RejectsRemovedRelativeProtocol)
{
  expect_config_error(
    migration_yaml("legacy_relative_v1", "aim_world"),
    "unknown serial.protocol: legacy_relative_v1");
}

TEST(V3MigrationConfig, RejectsContradictoryProtocolFramePairs)
{
  expect_config_error(
    migration_yaml("absolute_inertial_v3_lite_v1", "gimbal"),
    "absolute_inertial_v3_lite_v1 requires auto_aim.tracking_frame=aim_world");
}

TEST(V3MigrationConfig, RejectsEveryMissingMigrationFieldWithClearError)
{
  struct MissingFieldCase
  {
    const char * field;
    const char * expected_error;
  };
  const std::vector<MissingFieldCase> cases{
    {"serial.protocol", "missing serial.protocol"},
    {"auto_aim.tracking_frame", "missing auto_aim.tracking_frame"},
    {"serial.control_enable", "missing serial.control_enable"},
    {
      "auto_aim.enable_velocity_feedforward",
      "missing auto_aim.enable_velocity_feedforward",
    },
    {
      "auto_aim.enable_acceleration_feedforward",
      "missing auto_aim.enable_acceleration_feedforward",
    },
  };

  for (const auto & test_case : cases) {
    SCOPED_TRACE(test_case.field);
    expect_config_error(
      migration_yaml(
        "absolute_inertial_v3_lite_v1", "aim_world",
        false, false, false, true, test_case.field),
      test_case.expected_error);
  }
}

TEST(V3MigrationConfig, RejectsUnknownProtocolAndTrackingFrameWithClearError)
{
  expect_config_error(
    migration_yaml("absolute_inertial_v9", "aim_world"),
    "unknown serial.protocol: absolute_inertial_v9");
  expect_config_error(
    migration_yaml("absolute_inertial_v3_lite_v1", "world"),
    "unknown auto_aim.tracking_frame: world");
}

TEST(V3MigrationConfig, RejectsOldAbsoluteV3)
{
  expect_config_error(
    migration_yaml("absolute_inertial_v3", "aim_world"),
    "unknown serial.protocol: absolute_inertial_v3");
}

TEST(V3MigrationConfig, RejectsUnsupportedV3LiteFeedforward)
{
  expect_config_error(
    migration_yaml(
      "absolute_inertial_v3_lite_v1", "aim_world",
      false, true, false),
    "absolute_inertial_v3_lite_v1 does not support velocity or acceleration feedforward");
  expect_config_error(
    migration_yaml(
      "absolute_inertial_v3_lite_v1", "aim_world",
      false, true, true),
    "absolute_inertial_v3_lite_v1 does not support velocity or acceleration feedforward");
  expect_config_error(
    migration_yaml(
      "absolute_inertial_v3_lite_v1", "aim_world",
      false, false, true),
    "absolute_inertial_v3_lite_v1 does not support velocity or acceleration feedforward");
}

TEST(V3MigrationConfig, ProductionProfileIsAbsoluteV3)
{
  const auto profile_path =
    std::filesystem::path(__FILE__).parent_path().parent_path() /
    "configs/live_mer139_v3_lite.yaml";
  const auto root = YAML::LoadFile(profile_path.string());
  const auto config = sf2::tracking::config::load_migration_config(root);

  EXPECT_EQ(
    config.serial_protocol,
    sf2::tracking::config::SerialProtocol::absolute_inertial_v3_lite_v1);
  EXPECT_EQ(config.tracking_frame, sf2::tracking::config::TrackingFrame::aim_world);
  EXPECT_TRUE(config.require_quaternion);
  EXPECT_FALSE(config.enable_velocity_feedforward);
  EXPECT_FALSE(config.enable_acceleration_feedforward);
  EXPECT_FALSE(root["serial"]["tx_invert_yaw"]);
  EXPECT_FALSE(root["aim"]);
}
