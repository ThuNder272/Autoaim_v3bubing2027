#include "tracking/bridge_config.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace sf2
{
namespace tracking
{
namespace config
{
namespace
{
YAML::Node require_section(const YAML::Node & root, const std::string & section)
{
  const auto node = root[section];
  if (!node || !node.IsMap()) {
    throw std::runtime_error("missing " + section + " section");
  }
  return node;
}

std::string require_string(
  const YAML::Node & section, const std::string & section_name, const std::string & key)
{
  const auto node = section[key];
  if (!node || !node.IsScalar()) {
    throw std::runtime_error("missing " + section_name + "." + key);
  }
  try {
    return node.as<std::string>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error("invalid " + section_name + "." + key);
  }
}

bool require_bool(
  const YAML::Node & section, const std::string & section_name, const std::string & key)
{
  const auto node = section[key];
  if (!node || !node.IsScalar()) {
    throw std::runtime_error("missing " + section_name + "." + key);
  }
  try {
    return node.as<bool>();
  } catch (const YAML::Exception &) {
    throw std::runtime_error("invalid " + section_name + "." + key);
  }
}

SerialProtocol parse_serial_protocol(const std::string & protocol)
{
  if (protocol == "absolute_inertial_v3_lite_v1") {
    return SerialProtocol::absolute_inertial_v3_lite_v1;
  }
  throw std::runtime_error("unknown serial.protocol: " + protocol);
}

TrackingFrame parse_tracking_frame(const std::string & frame)
{
  if (frame == "gimbal") {
    return TrackingFrame::gimbal;
  }
  if (frame == "aim_world") {
    return TrackingFrame::aim_world;
  }
  throw std::runtime_error("unknown auto_aim.tracking_frame: " + frame);
}
}  // namespace

MigrationConfig load_migration_config(const YAML::Node & root)
{
  const auto serial = require_section(root, "serial");
  const auto auto_aim = require_section(root, "auto_aim");
  MigrationConfig config{
    parse_serial_protocol(require_string(serial, "serial", "protocol")),
    parse_tracking_frame(require_string(auto_aim, "auto_aim", "tracking_frame")),
    true,
    require_bool(serial, "serial", "control_enable"),
    require_bool(auto_aim, "auto_aim", "enable_velocity_feedforward"),
    require_bool(auto_aim, "auto_aim", "enable_acceleration_feedforward"),
  };

  if (config.tracking_frame != TrackingFrame::aim_world) {
    throw std::runtime_error(
            "absolute_inertial_v3_lite_v1 requires auto_aim.tracking_frame=aim_world");
  }
  if (config.enable_velocity_feedforward || config.enable_acceleration_feedforward) {
    throw std::runtime_error(
            "absolute_inertial_v3_lite_v1 does not support velocity or acceleration feedforward");
  }
  return config;
}

MigrationConfig load_migration_config(const std::string & config_path)
{
  try {
    return load_migration_config(YAML::LoadFile(config_path));
  } catch (const YAML::Exception & error) {
    throw std::runtime_error(
            "failed to load migration configuration '" + config_path + "': " + error.what());
  }
}

std::string normalize_enemy_color(std::string raw_color)
{
  std::transform(
    raw_color.begin(), raw_color.end(), raw_color.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (raw_color == "red" || raw_color == "blue") {
    return raw_color;
  }
  throw std::invalid_argument("enemy color must be 'red' or 'blue'");
}

std::vector<double> read_vector(
  const YAML::Node & root, const std::string & key, const std::vector<double> & fallback)
{
  if (root[key]) {
    return root[key].as<std::vector<double>>();
  }
  return fallback;
}

std::vector<double> read_nested_vector(
  const YAML::Node & root, const std::string & section, const std::string & key,
  const std::vector<double> & fallback)
{
  if (root[section] && root[section][key]) {
    return root[section][key].as<std::vector<double>>();
  }
  return fallback;
}

std::string read_nested_string(
  const YAML::Node & root, const std::string & section, const std::string & key,
  const std::string & fallback)
{
  if (root[section] && root[section][key]) {
    return root[section][key].as<std::string>();
  }
  return fallback;
}

bool read_nested_bool(
  const YAML::Node & root, const std::string & section, const std::string & key, bool fallback)
{
  if (root[section] && root[section][key]) {
    return root[section][key].as<bool>();
  }
  return fallback;
}

double read_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & key, double fallback)
{
  if (root[section] && root[section][key]) {
    return root[section][key].as<double>();
  }
  return fallback;
}

double read_nested_double_prefer(
  const YAML::Node & root, const std::string & primary_section, const std::string & fallback_section,
  const std::string & key, double fallback)
{
  return read_nested_double(root, primary_section, key, read_nested_double(root, fallback_section, key, fallback));
}

double read_deep_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key, double fallback)
{
  if (root[section] && root[section][subsection] && root[section][subsection][key]) {
    return root[section][subsection][key].as<double>();
  }
  return fallback;
}

bool read_deep_nested_bool(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key, bool fallback)
{
  if (root[section] && root[section][subsection] && root[section][subsection][key]) {
    return root[section][subsection][key].as<bool>();
  }
  return fallback;
}

int read_deep_nested_int(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key, int fallback)
{
  if (root[section] && root[section][subsection] && root[section][subsection][key]) {
    return root[section][subsection][key].as<int>();
  }
  return fallback;
}

std::optional<double> read_optional_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & key)
{
  if (root[section] && root[section][key]) {
    return root[section][key].as<double>();
  }
  return std::nullopt;
}

int read_nested_int(
  const YAML::Node & root, const std::string & section, const std::string & key, int fallback)
{
  if (root[section] && root[section][key]) {
    return root[section][key].as<int>();
  }
  return fallback;
}

std::optional<std::string> read_optional_deep_nested_string(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key)
{
  if (root[section] && root[section][subsection] && root[section][subsection][key]) {
    return root[section][subsection][key].as<std::string>();
  }
  return std::nullopt;
}

std::optional<double> read_optional_deep_nested_double(
  const YAML::Node & root, const std::string & section, const std::string & subsection,
  const std::string & key)
{
  if (root[section] && root[section][subsection] && root[section][subsection][key]) {
    return root[section][subsection][key].as<double>();
  }
  return std::nullopt;
}

std::string create_flattened_config(
  const std::string & config_path, const std::string & enemy_color_override)
{
  const auto root = YAML::LoadFile(config_path);

  const auto camera_matrix = root["camera_matrix"]
                               ? root["camera_matrix"].as<std::vector<double>>()
                               : read_nested_vector(
                                   root, "pnp", "camera_matrix",
                                   {1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0});
  const auto distort_coeffs = root["distort_coeffs"]
                                ? root["distort_coeffs"].as<std::vector<double>>()
                                : read_nested_vector(root, "pnp", "dist_coeffs", {0, 0, 0, 0, 0});
  const auto r_gimbal2imubody = read_vector(
    root, "R_gimbal2imubody", {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
  const auto r_camera2gimbal = read_vector(
    root, "R_camera2gimbal", {0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0});
  const auto t_camera2gimbal = read_vector(root, "t_camera2gimbal", {0.0, 0.0, 0.042});

  const auto enemy_color = normalize_enemy_color(
    !enemy_color_override.empty()
      ? enemy_color_override
      : read_nested_string(
          root, "auto_aim", "enemy_color",
          read_nested_string(root, "detector", "enemy_color", "blue")));

  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "enemy_color" << YAML::Value << enemy_color;
  out << YAML::Key << "min_detect_count" << YAML::Value
      << read_nested_int(root, "auto_aim", "min_detect_count", 2);
  out << YAML::Key << "max_temp_lost_count" << YAML::Value
      << read_nested_int(root, "auto_aim", "max_temp_lost_count", 8);
  out << YAML::Key << "outpost_max_temp_lost_count" << YAML::Value
      << read_nested_int(root, "auto_aim", "outpost_max_temp_lost_count", 12);
  out << YAML::Key << "outpost_fixed_omega_rad_s" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "outpost", "fixed_omega_rad_s", 2.5132741229);
  out << YAML::Key << "outpost_direction_window_frames" << YAML::Value
      << read_deep_nested_int(root, "auto_aim", "outpost", "direction_window_frames", 30);
  out << YAML::Key << "outpost_direction_compare_interval" << YAML::Value
      << read_deep_nested_int(root, "auto_aim", "outpost", "direction_compare_interval", 3);
  out << YAML::Key << "outpost_stable_angle_threshold_rad" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "outpost", "stable_angle_threshold_rad", 0.005);
  out << YAML::Key << "outpost_jump_angle_threshold_rad" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "outpost", "jump_angle_threshold_rad", 0.4);
  out << YAML::Key << "outpost_min_valid_votes" << YAML::Value
      << read_deep_nested_int(root, "auto_aim", "outpost", "min_valid_votes", 18);
  out << YAML::Key << "outpost_winner_ratio" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "outpost", "winner_ratio", 0.65);
  out << YAML::Key << "outpost_max_abs_height_offset_m" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "outpost", "max_abs_height_offset_m", 0.15);
  out << YAML::Key << "yaw_offset" << YAML::Value
      << read_nested_double(root, "auto_aim", "yaw_offset_deg", 0.0);
  out << YAML::Key << "pitch_offset" << YAML::Value
      << read_nested_double(root, "auto_aim", "pitch_offset_deg", 0.0);
  out << YAML::Key << "comming_angle" << YAML::Value
      << read_nested_double(root, "auto_aim", "comming_angle_deg", 60.0);
  out << YAML::Key << "leaving_angle" << YAML::Value
      << read_nested_double(root, "auto_aim", "leaving_angle_deg", 30.0);
  out << YAML::Key << "high_speed_delay_time" << YAML::Value
      << read_nested_double(root, "auto_aim", "high_speed_delay_time", 0.10);
  out << YAML::Key << "low_speed_delay_time" << YAML::Value
      << read_nested_double(root, "auto_aim", "low_speed_delay_time", 0.05);
  out << YAML::Key << "decision_speed" << YAML::Value
      << read_nested_double(root, "auto_aim", "decision_speed", 2.0);
  // EKF 过程噪声(越大越信量测、红框贴黄框越紧);缺省保持历史值 4/8/0.4
  out << YAML::Key << "ekf_process_noise_xy" << YAML::Value
      << read_nested_double(root, "auto_aim", "ekf_process_noise_xy", 4.0);
  out << YAML::Key << "ekf_process_noise_yaw" << YAML::Value
      << read_nested_double(root, "auto_aim", "ekf_process_noise_yaw", 8.0);
  out << YAML::Key << "ekf_process_noise_z" << YAML::Value
      << read_nested_double(root, "auto_aim", "ekf_process_noise_z", 0.4);
  // 观测距离噪声系数(RPS26: R_dist = k·d²·(偏角²+1))
  out << YAML::Key << "observation_distance_noise_k" << YAML::Value
      << read_nested_double(root, "auto_aim", "observation_distance_noise_k", 0.0125);
  // 方位/距离观测噪声按 PnP 重投影误差自适应的拐点(px)
  out << YAML::Key << "observation_pnp_noise_k" << YAML::Value
      << read_nested_double(root, "auto_aim", "observation_pnp_noise_k", 2.0);
  out << YAML::Key << "enable_air_resistance_compensation" << YAML::Value
      << read_deep_nested_bool(root, "auto_aim", "ballistics", "enable_air_resistance_compensation", false);
  out << YAML::Key << "air_resistance_k" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "ballistics", "resistance_k", 0.022928514188);
  out << YAML::Key << "gravity_mps2" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "ballistics", "gravity_mps2", 9.7833);
  // 新键仅在配置中显式存在时写出,Aimer 侧缺省行为才不受影响
  if (const auto model = read_optional_deep_nested_string(root, "auto_aim", "ballistics", "model")) {
    out << YAML::Key << "ballistic_model" << YAML::Value << *model;
  }
  if (const auto bullet_type =
        read_optional_deep_nested_string(root, "auto_aim", "ballistics", "bullet_type")) {
    out << YAML::Key << "bullet_type" << YAML::Value << *bullet_type;
  }
  if (const auto k_small =
        read_optional_deep_nested_double(root, "auto_aim", "ballistics", "resistance_k_small")) {
    out << YAML::Key << "air_resistance_k_small" << YAML::Value << *k_small;
  }
  if (const auto k_large =
        read_optional_deep_nested_double(root, "auto_aim", "ballistics", "resistance_k_large")) {
    out << YAML::Key << "air_resistance_k_large" << YAML::Value << *k_large;
  }
  if (const auto k_glowing_large = read_optional_deep_nested_double(
        root, "auto_aim", "ballistics", "resistance_k_glowing_large")) {
    out << YAML::Key << "air_resistance_k_glowing_large" << YAML::Value << *k_glowing_large;
  }
  out << YAML::Key << "spin_enter_speed" << YAML::Value
      << read_nested_double(root, "auto_aim", "spin_enter_speed", 2.0);
  out << YAML::Key << "spin_exit_speed" << YAML::Value
      << read_nested_double(root, "auto_aim", "spin_exit_speed", 1.5);
  out << YAML::Key << "window_hysteresis" << YAML::Value
      << read_nested_double(root, "auto_aim", "window_hysteresis", 0.0);
  out << YAML::Key << "attack_preaim" << YAML::Value
      << read_nested_bool(root, "auto_aim", "attack_preaim", false);
  out << YAML::Key << "preaim_window_deg" << YAML::Value
      << read_nested_double(root, "auto_aim", "preaim_window_deg", 25.0);
  out << YAML::Key << "degraded_angle_speed" << YAML::Value
      << read_nested_double(root, "auto_aim", "degraded_angle_speed", 0.0);
  out << YAML::Key << "fire_shoot_delay_s" << YAML::Value
      << std::max(0.0, read_nested_double(root, "fire", "shoot_delay_ms", 0.0) / 1000.0);
  out << YAML::Key << "tracker_keep_last_id_area_ratio" << YAML::Value
      << read_nested_double(root, "auto_aim", "tracker_keep_last_id_area_ratio", 0.90);
  out << YAML::Key << "tracker_keep_last_score_margin_rad" << YAML::Value
      << read_nested_double(root, "auto_aim", "tracker_keep_last_score_margin_rad", 0.18);
  out << YAML::Key << "tracker_keep_last_distance_margin_m" << YAML::Value
      << read_nested_double(root, "auto_aim", "tracker_keep_last_distance_margin_m", 0.15);
  out << YAML::Key << "target_switch_hold_margin_rad" << YAML::Value
      << read_nested_double(root, "auto_aim", "target_switch_hold_margin_rad", 0.18);
  out << YAML::Key << "target_switch_confirm_frames" << YAML::Value
      << read_nested_int(root, "auto_aim", "target_switch_confirm_frames", 2);
  // 清单 6.2/6.3:tracker 关联模式与卡方 gate,默认 score / 13.277 保持既有行为
  out << YAML::Key << "tracker_association_mode" << YAML::Value
      << read_optional_deep_nested_string(root, "auto_aim", "tracker", "association_mode")
           .value_or("score");
  out << YAML::Key << "tracker_assoc_gate_chi2" << YAML::Value
      << read_deep_nested_double(root, "auto_aim", "tracker", "assoc_gate_chi2", 13.277);

  if (const auto left = read_optional_nested_double(root, "auto_aim", "left_yaw_offset_deg")) {
    out << YAML::Key << "left_yaw_offset" << YAML::Value << *left;
  }
  if (const auto right = read_optional_nested_double(root, "auto_aim", "right_yaw_offset_deg")) {
    out << YAML::Key << "right_yaw_offset" << YAML::Value << *right;
  }

  out << YAML::Key << "camera_matrix" << YAML::Value << camera_matrix;
  out << YAML::Key << "distort_coeffs" << YAML::Value << distort_coeffs;
  out << YAML::Key << "max_pnp_error" << YAML::Value
      << read_nested_double(root, "pnp", "max_pnp_error", 5.0);
  out << YAML::Key << "armor_model_scale" << YAML::Value
      << read_nested_double(root, "pnp", "model_scale", 1.0);
  out << YAML::Key << "R_gimbal2imubody" << YAML::Value << r_gimbal2imubody;
  out << YAML::Key << "R_camera2gimbal" << YAML::Value << r_camera2gimbal;
  out << YAML::Key << "t_camera2gimbal" << YAML::Value << t_camera2gimbal;
  out << YAML::EndMap;

  const auto stamp = std::to_string(
    std::chrono::steady_clock::now().time_since_epoch().count());
  const auto path =
    std::filesystem::temp_directory_path() / ("sf2_auto_aim_bridge_" + stamp + ".yaml");
  std::ofstream stream(path);
  if (!stream.is_open()) {
    throw std::runtime_error("failed to create flattened auto_aim config");
  }
  stream << out.c_str();
  return path.string();
}

}  // namespace config
}  // namespace tracking
}  // namespace sf2
