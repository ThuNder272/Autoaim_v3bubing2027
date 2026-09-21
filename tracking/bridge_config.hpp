#ifndef SF2_CPP__TRACKING__BRIDGE_CONFIG_HPP
#define SF2_CPP__TRACKING__BRIDGE_CONFIG_HPP

#include <optional>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace sf2
{
namespace tracking
{
namespace config
{

enum class SerialProtocol
{
  legacy_relative_v1,
  absolute_inertial_v3,
};

enum class TrackingFrame
{
  gimbal,
  aim_world,
};

struct MigrationConfig
{
  SerialProtocol serial_protocol;
  TrackingFrame tracking_frame;
  bool require_quaternion;
  bool v3_control_enable;
  bool enable_velocity_feedforward;
  bool enable_acceleration_feedforward;
};

MigrationConfig load_migration_config(const YAML::Node & root);

MigrationConfig load_migration_config(const std::string & config_path);

std::string normalize_enemy_color(std::string raw_color);

std::vector<double> read_vector(
  const YAML::Node & root, const std::string & key, const std::vector<double> & fallback);

std::vector<double> read_nested_vector(
  const YAML::Node & root, const std::string & section, const std::string & key,
  const std::vector<double> & fallback);

std::string read_nested_string(
  const YAML::Node & root, const std::string & section, const std::string & key,
  const std::string & fallback);

double read_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & key, double fallback);

double read_nested_double_prefer(
  const YAML::Node & root, const std::string & primary_section, const std::string & fallback_section,
  const std::string & key, double fallback);

double read_deep_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key, double fallback);

bool read_deep_nested_bool(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key, bool fallback);

int read_deep_nested_int(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key, int fallback);

std::optional<double> read_optional_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & key);

std::optional<std::string> read_optional_deep_nested_string(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key);

std::optional<double> read_optional_deep_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key);

int read_nested_int(
  const YAML::Node & root, const std::string & section, const std::string & key, int fallback);

std::string create_flattened_config(
  const std::string & config_path, const std::string & enemy_color_override);

}  // namespace config
}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__BRIDGE_CONFIG_HPP
