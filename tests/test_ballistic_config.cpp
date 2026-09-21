#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include <yaml-cpp/yaml.h>

#include "tracking/bridge_config.hpp"

namespace
{
std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_ballistic_cfg_" +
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
}  // namespace

// 新键(auto_aim.ballistics.model / bullet_type / resistance_k_*)存在时必须透传到
// Aimer 读取的扁平配置(清单 5.1/5.2)。
TEST(BallisticsConfigFlatten, ForwardsModelBulletTypeAndPerBulletK)
{
  const auto input_path = write_temp_yaml(
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  ballistics:\n"
    "    enable_air_resistance_compensation: true\n"
    "    resistance_k: 0.0229\n"
    "    gravity_mps2: 9.7833\n"
    "    model: rk4\n"
    "    bullet_type: large\n"
    "    resistance_k_small: 0.01903\n"
    "    resistance_k_large: 0.00556\n"
    "    resistance_k_glowing_large: 0.00530\n");
  std::string flat_path;
  try {
    flat_path = sf2::tracking::config::create_flattened_config(input_path, "");
    const auto flat = YAML::LoadFile(flat_path);
    // 旧键保持不变
    EXPECT_EQ(flat["enable_air_resistance_compensation"].as<bool>(), true);
    EXPECT_DOUBLE_EQ(flat["air_resistance_k"].as<double>(), 0.0229);
    EXPECT_DOUBLE_EQ(flat["gravity_mps2"].as<double>(), 9.7833);
    // 新键透传
    EXPECT_EQ(flat["ballistic_model"].as<std::string>(), "rk4");
    EXPECT_EQ(flat["bullet_type"].as<std::string>(), "large");
    EXPECT_DOUBLE_EQ(flat["air_resistance_k_small"].as<double>(), 0.01903);
    EXPECT_DOUBLE_EQ(flat["air_resistance_k_large"].as<double>(), 0.00556);
    EXPECT_DOUBLE_EQ(flat["air_resistance_k_glowing_large"].as<double>(), 0.00530);
  } catch (...) {
    remove_if_exists(input_path);
    remove_if_exists(flat_path);
    throw;
  }
  remove_if_exists(input_path);
  remove_if_exists(flat_path);
}

// 旧配置(无新键)不得被写入新键,Aimer 侧才能维持缺省行为。
TEST(BallisticsConfigFlatten, OmitsNewKeysWhenAbsent)
{
  const auto input_path = write_temp_yaml(
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  ballistics:\n"
    "    enable_air_resistance_compensation: false\n"
    "    resistance_k: 0.022928514188\n"
    "    gravity_mps2: 9.7833\n");
  std::string flat_path;
  try {
    flat_path = sf2::tracking::config::create_flattened_config(input_path, "");
    const auto flat = YAML::LoadFile(flat_path);
    EXPECT_EQ(flat["enable_air_resistance_compensation"].as<bool>(), false);
    EXPECT_DOUBLE_EQ(flat["air_resistance_k"].as<double>(), 0.022928514188);
    EXPECT_FALSE(flat["ballistic_model"]);
    EXPECT_FALSE(flat["bullet_type"]);
    EXPECT_FALSE(flat["air_resistance_k_small"]);
    EXPECT_FALSE(flat["air_resistance_k_large"]);
    EXPECT_FALSE(flat["air_resistance_k_glowing_large"]);
  } catch (...) {
    remove_if_exists(input_path);
    remove_if_exists(flat_path);
    throw;
  }
  remove_if_exists(input_path);
  remove_if_exists(flat_path);
}

// 清单 6.2/6.3:tracker 关联配置(auto_aim.tracker.*)透传到扁平配置;
// 缺省时写默认值 score / 13.277(保持打分关联现行为)。
TEST(BallisticsConfigFlatten, ForwardsTrackerAssociationKeysWithDefaults)
{
  const auto input_path = write_temp_yaml(
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  tracker:\n"
    "    association_mode: mahalanobis\n"
    "    assoc_gate_chi2: 11.143\n");
  const auto default_path = write_temp_yaml(
    "auto_aim:\n"
    "  enemy_color: blue\n");
  std::string flat_path;
  std::string default_flat_path;
  try {
    flat_path = sf2::tracking::config::create_flattened_config(input_path, "");
    const auto flat = YAML::LoadFile(flat_path);
    EXPECT_EQ(flat["tracker_association_mode"].as<std::string>(), "mahalanobis");
    EXPECT_DOUBLE_EQ(flat["tracker_assoc_gate_chi2"].as<double>(), 11.143);

    default_flat_path = sf2::tracking::config::create_flattened_config(default_path, "");
    const auto default_flat = YAML::LoadFile(default_flat_path);
    EXPECT_EQ(default_flat["tracker_association_mode"].as<std::string>(), "score");
    EXPECT_DOUBLE_EQ(default_flat["tracker_assoc_gate_chi2"].as<double>(), 13.277);
  } catch (...) {
    remove_if_exists(input_path);
    remove_if_exists(default_path);
    remove_if_exists(flat_path);
    remove_if_exists(default_flat_path);
    throw;
  }
  remove_if_exists(input_path);
  remove_if_exists(default_path);
  remove_if_exists(flat_path);
  remove_if_exists(default_flat_path);
}
