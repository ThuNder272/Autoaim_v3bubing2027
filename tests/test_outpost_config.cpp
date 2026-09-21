#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "solver.hpp"
#include "target.hpp"
#include "tracker.hpp"
#include "tracking/bridge_config.hpp"

namespace
{
std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_outpost_cfg_" +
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

std::string nested_outpost_yaml(double winner_ratio)
{
  return
    "auto_aim:\n"
    "  enemy_color: blue\n"
    "  outpost:\n"
    "    fixed_omega_rad_s: 2.4\n"
    "    direction_window_frames: 24\n"
    "    direction_compare_interval: 2\n"
    "    stable_angle_threshold_rad: 0.006\n"
    "    jump_angle_threshold_rad: 0.3\n"
    "    min_valid_votes: 15\n"
    "    winner_ratio: " +
    std::to_string(winner_ratio) +
    "\n"
    "    max_abs_height_offset_m: 0.12\n";
}
}  // namespace

TEST(OutpostConfigFlatten, EmitsNestedOutpostKeys)
{
  const auto input_path = write_temp_yaml(nested_outpost_yaml(0.7));
  std::string flat_path;
  try {
    flat_path = sf2::tracking::config::create_flattened_config(input_path, "");
    const auto flat = YAML::LoadFile(flat_path);
    EXPECT_DOUBLE_EQ(flat["outpost_fixed_omega_rad_s"].as<double>(), 2.4);
    EXPECT_EQ(flat["outpost_direction_window_frames"].as<int>(), 24);
    EXPECT_EQ(flat["outpost_direction_compare_interval"].as<int>(), 2);
    EXPECT_DOUBLE_EQ(flat["outpost_stable_angle_threshold_rad"].as<double>(), 0.006);
    EXPECT_DOUBLE_EQ(flat["outpost_jump_angle_threshold_rad"].as<double>(), 0.3);
    EXPECT_EQ(flat["outpost_min_valid_votes"].as<int>(), 15);
    EXPECT_DOUBLE_EQ(flat["outpost_winner_ratio"].as<double>(), 0.7);
    EXPECT_DOUBLE_EQ(flat["outpost_max_abs_height_offset_m"].as<double>(), 0.12);
  } catch (...) {
    remove_if_exists(input_path);
    remove_if_exists(flat_path);
    throw;
  }
  remove_if_exists(input_path);
  remove_if_exists(flat_path);
}

TEST(OutpostConfig, InvalidWinnerRatioRejectsTrackerStartup)
{
  const auto input_path = write_temp_yaml(nested_outpost_yaml(0.5));
  std::string flat_path;
  try {
    flat_path = sf2::tracking::config::create_flattened_config(input_path, "");
    auto_aim::Solver solver(flat_path);
    EXPECT_THROW(auto_aim::Tracker tracker(flat_path, solver), std::invalid_argument);
  } catch (...) {
    remove_if_exists(input_path);
    remove_if_exists(flat_path);
    throw;
  }
  remove_if_exists(input_path);
  remove_if_exists(flat_path);
}

TEST(OutpostConfig, DeterministicTargetInitializesSafeIdentity)
{
  auto_aim::Target target(1.0, 0.0, 0.2, 0.0);
  EXPECT_EQ(target.name, auto_aim::ArmorName::one);
  EXPECT_EQ(target.armor_type, auto_aim::ArmorType::small);
}
