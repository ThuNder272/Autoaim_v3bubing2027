#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <list>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "armor.hpp"
#include "solver.hpp"
#include "tracker.hpp"

namespace auto_aim
{
namespace
{
using namespace std::chrono_literals;

constexpr float kImageWidth = 640.f;
constexpr float kImageHeight = 640.f;
constexpr int kOutpostClassId = 18;  // blue, outpost, small
constexpr int kThreeClassId = 9;     // blue, three, small

std::string write_temp_yaml(const std::string & contents)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_outpost_lock_" +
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

// Flat YAML: Tracker and Solver read top-level keys, not nested auto_aim/pnp.
std::string tracker_solver_yaml()
{
  return
    "enemy_color: blue\n"
    "min_detect_count: 1\n"
    "max_temp_lost_count: 8\n"
    "outpost_max_temp_lost_count: 2\n"
    "outpost_fixed_omega_rad_s: 2.5132741229\n"
    "outpost_direction_window_frames: 30\n"
    "outpost_direction_compare_interval: 3\n"
    "outpost_stable_angle_threshold_rad: 0.005\n"
    "outpost_jump_angle_threshold_rad: 0.4\n"
    "outpost_min_valid_votes: 18\n"
    "outpost_winner_ratio: 0.65\n"
    "outpost_max_abs_height_offset_m: 0.15\n"
    "camera_matrix: [1400.0, 0.0, 320.0, 0.0, 1400.0, 320.0, 0.0, 0.0, 1.0]\n"
    "distort_coeffs: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
    "max_pnp_error: 5.0\n"
    "R_gimbal2imubody: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
    "R_camera2gimbal: [0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0]\n"
    "t_camera2gimbal: [0.0, 0.0, 0.0]\n";
}

Armor make_reprojected_armor(
  const Solver & solver, int class_id, const Eigen::Vector3d & xyz_in_world, double yaw)
{
  Armor probe(class_id, 1.0f, cv::Rect(), std::vector<cv::Point2f>(4, cv::Point2f(0.f, 0.f)));
  const auto points = solver.reproject_armor(xyz_in_world, yaw, probe.type, probe.name);
  const cv::Rect box = cv::boundingRect(points);
  Armor armor(class_id, 1.0f, box, points);
  armor.priority = ArmorPriority::first;
  armor.center_norm = cv::Point2f(armor.center.x / kImageWidth, armor.center.y / kImageHeight);
  armor.box = box;
  return armor;
}

std::list<Armor> outpost_only(const Solver & solver)
{
  return {make_reprojected_armor(solver, kOutpostClassId, {2.0, 0.0, 0.0}, 0.0)};
}

std::list<Armor> normal_only(const Solver & solver)
{
  return {make_reprojected_armor(solver, kThreeClassId, {2.0, 0.2, 0.0}, 0.0)};
}
}  // namespace

TEST(OutpostTrackerLock, IgnoresNormalVehicleUntilOutpostIsLost)
{
  const auto yaml_path = write_temp_yaml(tracker_solver_yaml());
  struct TempYaml
  {
    std::string path;
    ~TempYaml() { remove_if_exists(path); }
  } guard{yaml_path};

  Solver solver(yaml_path);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  Tracker tracker(yaml_path, solver);
  const auto t0 = std::chrono::steady_clock::now();

  auto outpost = outpost_only(solver);
  ASSERT_EQ(outpost.front().name, ArmorName::outpost);
  ASSERT_EQ(outpost.front().type, ArmorType::small);
  auto targets = tracker.track(outpost, t0, false);
  ASSERT_FALSE(targets.empty());
  EXPECT_EQ(targets.front().name, ArmorName::outpost);

  outpost = outpost_only(solver);
  targets = tracker.track(outpost, t0 + 5ms, false);
  ASSERT_FALSE(targets.empty());
  EXPECT_EQ(tracker.state(), "tracking");

  auto normal = normal_only(solver);
  ASSERT_EQ(normal.front().name, ArmorName::three);
  ASSERT_EQ(normal.front().type, ArmorType::small);
  targets = tracker.track(normal, t0 + 10ms, false);
  EXPECT_EQ(tracker.state(), "temp_lost");
  ASSERT_FALSE(targets.empty());
  EXPECT_EQ(targets.front().name, ArmorName::outpost);

  normal = normal_only(solver);
  tracker.track(normal, t0 + 20ms, false);
  EXPECT_EQ(tracker.state(), "temp_lost");

  normal = normal_only(solver);
  tracker.track(normal, t0 + 30ms, false);
  EXPECT_EQ(tracker.state(), "lost");

  normal = normal_only(solver);
  targets = tracker.track(normal, t0 + 40ms, false);
  ASSERT_FALSE(targets.empty());
  EXPECT_EQ(targets.front().name, ArmorName::three);
}

TEST(TrackerLock, MissedFrameClearsThisFrameObservationFlag)
{
  const auto config_path = write_temp_yaml(tracker_solver_yaml());
  Solver solver(config_path);
  Tracker tracker(config_path, solver);
  const auto t0 = std::chrono::steady_clock::now();

  auto armors = normal_only(solver);
  tracker.track(armors, t0, false);
  armors = normal_only(solver);
  tracker.track(armors, t0 + 5ms, false);
  ASSERT_EQ(tracker.state(), "tracking");
  ASSERT_TRUE(tracker.last_selection_info().selected_observation_available);

  std::list<Armor> none;
  tracker.track(none, t0 + 10ms, false);
  EXPECT_EQ(tracker.state(), "temp_lost");
  EXPECT_FALSE(tracker.last_selection_info().selected_observation_available);

  remove_if_exists(config_path);
}
}  // namespace auto_aim
