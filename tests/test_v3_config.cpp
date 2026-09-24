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
    "serial.require_quaternion", "require_quaternion",
    require_quaternion ? "true" : "false");
  add_field(
    "serial.v3_control_enable", "v3_control_enable",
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
  struct PairCase
  {
    const char * protocol;
    const char * tracking_frame;
    const char * expected_error;
  };
  const std::vector<PairCase> cases{
    {
      "absolute_inertial_v3", "gimbal",
      "absolute_inertial_v3 requires auto_aim.tracking_frame=aim_world",
    },
    {
      "legacy_relative_v1", "aim_world",
      "legacy_relative_v1 requires auto_aim.tracking_frame=gimbal",
    },
  };

  for (const auto & test_case : cases) {
    SCOPED_TRACE(test_case.protocol);
    expect_config_error(
      migration_yaml(test_case.protocol, test_case.tracking_frame), test_case.expected_error);
  }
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
    {"serial.require_quaternion", "missing serial.require_quaternion"},
    {"serial.v3_control_enable", "missing serial.v3_control_enable"},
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
      migration_yaml("absolute_inertial_v3", "aim_world", false, false, false, true, test_case.field),
      test_case.expected_error);
  }
}

TEST(V3MigrationConfig, RejectsUnknownProtocolAndTrackingFrameWithClearError)
{
  expect_config_error(
    migration_yaml("absolute_inertial_v9", "aim_world"),
    "unknown serial.protocol: absolute_inertial_v9");
  expect_config_error(
    migration_yaml("absolute_inertial_v3", "world"),
    "unknown auto_aim.tracking_frame: world");
}

TEST(V3MigrationConfig, RequiresQuaternionForV3)
{
  expect_config_error(
    migration_yaml("absolute_inertial_v3", "aim_world", false, false, false, false),
    "absolute_inertial_v3 requires serial.require_quaternion=true");
}

TEST(V3MigrationConfig, RejectsAccelerationBeforeVelocityInEveryInvalidCombination)
{
  struct AccelerationCase
  {
    const char * protocol;
    const char * tracking_frame;
    const char * expected_error;
  };
  const std::vector<AccelerationCase> cases{
    {
      "absolute_inertial_v3", "aim_world",
      "enable_acceleration_feedforward requires auto_aim.enable_velocity_feedforward=true",
    },
    {
      "legacy_relative_v1", "gimbal",
      "legacy_relative_v1 requires all v3 control stages disabled",
    },
    {
      "legacy_relative_v1", "aim_world",
      "legacy_relative_v1 requires auto_aim.tracking_frame=gimbal",
    },
  };

  for (const auto & test_case : cases) {
    SCOPED_TRACE(test_case.protocol);
    expect_config_error(
      migration_yaml(test_case.protocol, test_case.tracking_frame, false, false, true),
      test_case.expected_error);
  }
  EXPECT_NO_THROW(
    load_config("absolute_inertial_v3", "aim_world", false, true, true));
}

TEST(V3MigrationConfig, KeepsEveryV3GateOutOfTheLegacyStrategy)
{
  struct LegacyGateCase
  {
    bool v3_control_enable;
    bool velocity_feedforward;
    bool acceleration_feedforward;
  };
  const std::vector<LegacyGateCase> cases{
    {true, false, false},
    {false, true, false},
    {false, false, true},
  };

  for (const auto & test_case : cases) {
    expect_config_error(
      migration_yaml(
        "legacy_relative_v1", "gimbal", test_case.v3_control_enable,
        test_case.velocity_feedforward, test_case.acceleration_feedforward),
      "legacy_relative_v1 requires all v3 control stages disabled");
  }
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
  EXPECT_FALSE(root["fire"]["enabled"].as<bool>());
  EXPECT_TRUE(root["trace"]["enabled"].as<bool>());
  EXPECT_EQ(
    root["trace"]["output_path"].as<std::string>(),
    "../build/live_mer139_v3_trace.csv");
  EXPECT_LE(root["trace"]["flush_interval"].as<int>(), 10);

  EXPECT_FALSE(root["serial"]["tx_invert_yaw"]);
  EXPECT_FALSE(root["serial"]["tx_invert_pitch"]);
  EXPECT_FALSE(root["serial"]["uart_deadzone_yaw_deg"]);
  EXPECT_FALSE(root["serial"]["uart_deadzone_pitch_deg"]);
  EXPECT_FALSE(root["serial"]["uart_max_step_yaw_deg"]);
  EXPECT_FALSE(root["serial"]["uart_max_step_pitch_deg"]);
  EXPECT_FALSE(root["serial"]["pose_prefer_quaternion"]);
  EXPECT_FALSE(root["aim"]);
}
