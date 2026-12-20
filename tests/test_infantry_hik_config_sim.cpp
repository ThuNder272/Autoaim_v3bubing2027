#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <list>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "aimer.hpp"
#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tools/math_tools.hpp"
#include "tracker.hpp"
#include "tracking/auto_aim_bridge.hpp"
#include "tracking/bridge_config.hpp"
#include "vision/detection_types.hpp"

namespace auto_aim
{
namespace
{
using namespace std::chrono_literals;

constexpr int kThreeBlueSmallClassId = 9;  // blue, three, small (4-armor infantry)
constexpr double kTargetCenterX = 3.5;
constexpr double kTargetCenterY = 0.0;
constexpr double kTargetCenterZ = 0.0;
constexpr double kRadius1 = 0.22;
constexpr double kRadius2 = 0.20;
constexpr double kBulletSpeedMps = 15.5;
constexpr double kMaxVisibleFaceRad = 62.0 * CV_PI / 180.0;
constexpr double kPi = 3.14159265358979323846;

struct TempFlattenedYaml
{
  std::string path;
  explicit TempFlattenedYaml(const std::string & source_config_path)
  : path(sf2::tracking::config::create_flattened_config(source_config_path, ""))
  {
  }
  ~TempFlattenedYaml()
  {
    std::error_code ec;
    std::filesystem::remove(path, ec);
  }
};

std::string repo_config_path(const std::string & filename)
{
  return std::string(SF2_SOURCE_DIR) + "/configs/" + filename;
}

std::list<Armor> synthesize_hik_frame(
  const Solver & solver, double theta, std::mt19937 & rng, double pixel_noise_sigma = 0.35)
{
  std::list<Armor> armors;
  std::normal_distribution<double> noise_dist(0.0, pixel_noise_sigma);
  const double center_yaw = std::atan2(kTargetCenterY, kTargetCenterX);

  for (int i = 0; i < 4; ++i) {
    const double angle = tools::limit_rad(theta + i * (kPi / 2.0));
    const double face = tools::limit_rad(angle - center_yaw);
    if (std::abs(face) >= kMaxVisibleFaceRad) {
      continue;
    }

    const double radius = (i % 2 == 0) ? kRadius1 : kRadius2;
    const Eigen::Vector3d xyz{
      kTargetCenterX - radius * std::cos(angle),
      kTargetCenterY - radius * std::sin(angle),
      kTargetCenterZ};

    auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::three);
    if (kps.size() != 4) {
      continue;
    }
    for (auto & pt : kps) {
      pt.x += static_cast<float>(noise_dist(rng));
      pt.y += static_cast<float>(noise_dist(rng));
    }

    const cv::Rect raw_box = cv::boundingRect(kps);
    const cv::Rect clamped_box = raw_box & cv::Rect(0, 0, 640, 640);
    if (clamped_box.width <= 0 || clamped_box.height <= 0) {
      continue;
    }

    Armor armor(kThreeBlueSmallClassId, 0.92f, clamped_box, std::move(kps));
    armor.center_norm = cv::Point2f(armor.center.x / 640.0f, armor.center.y / 640.0f);
    armors.push_back(std::move(armor));
  }

  return armors;
}

struct SpinSimResult
{
  int total_frames = 0;
  int warmup_frames = 0;
  double first_spin_converge_s = -1.0;
  int spin_mode_frames = 0;
  int det2_frames = 0;
  int det2_dual_updated = 0;
  int rapid_bounces_250ms = 0;
  int bound_violations = 0;
  int dead_center_frames = 0;
  int same_plate_checks = 0;
  int same_plate_lead_ok = 0;
  int aimed_plate_lead_checks = 0;
  int aimed_plate_lead_ok = 0;
  double max_abs_delta_deg = 0.0;
  double omega_min = 0.0;
  double omega_max = 0.0;
  double omega_mean = 0.0;
};

SpinSimResult run_spin_simulation(
  const std::string & flattened_yaml, double omega_true, int num_frames, double warmup_s,
  unsigned int seed)
{
  Solver solver(flattened_yaml);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());
  Tracker tracker(flattened_yaml, solver, TrackingFrame::aim_world);
  Aimer aimer(flattened_yaml);

  std::mt19937 rng(seed);
  const auto t0 = std::chrono::steady_clock::now();
  const double center_yaw = std::atan2(kTargetCenterY, kTargetCenterX);

  SpinSimResult res;
  res.total_frames = num_frames;

  std::vector<std::pair<double, int>> cmd_transitions;
  int last_cmd_id = -1;
  double omega_sum = 0.0;
  bool first_post = true;

  for (int f = 0; f < num_frames; ++f) {
    const double t_sec = f * 0.01;
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    const double theta = omega_true * t_sec;

    auto armors = synthesize_hik_frame(solver, theta, rng, 0.35);
    const int det_count = static_cast<int>(armors.size());

    // Keep copies of solved world positions per frame to verify lead direction
    std::list<Target> targets = tracker.track(armors, t, true);
    const auto sel_info = tracker.last_selection_info();

    if (targets.empty()) {
      continue;
    }

    const io::Command cmd = aimer.aim(targets, t, kBulletSpeedMps, false);
    const double omega_est = targets.front().ekf_x()[7];

    if (res.first_spin_converge_s < 0.0) {
      if ((omega_true < 0 && omega_est <= omega_true + 0.7) ||
          (omega_true > 0 && omega_est >= omega_true - 0.7))
      {
        res.first_spin_converge_s = t_sec;
      }
    }

    if (t_sec >= warmup_s) {
      res.warmup_frames++;
      if (first_post) {
        res.omega_min = res.omega_max = omega_est;
        first_post = false;
      } else {
        res.omega_min = std::min(res.omega_min, omega_est);
        res.omega_max = std::max(res.omega_max, omega_est);
      }
      omega_sum += omega_est;

      if (aimer.debug_spin_mode) {
        res.spin_mode_frames++;
      }

      if (det_count >= 2 && tracker.state() == "tracking") {
        res.det2_frames++;
        if (sel_info.n_updated_armors >= 2) {
          res.det2_dual_updated++;
        }
      }

      if (cmd.control && aimer.debug_aim_point.valid) {
        const int aim_id = aimer.debug_aim_point.armor_id;
        if (aim_id != last_cmd_id) {
          cmd_transitions.emplace_back(t_sec, aim_id);
          last_cmd_id = aim_id;
        }

        const double aim_delta_deg =
          std::abs(tools::limit_rad(aimer.debug_aim_point.xyza[3] - center_yaw)) * 180.0 / kPi;
        res.max_abs_delta_deg = std::max(res.max_abs_delta_deg, aim_delta_deg);
        if (aimer.debug_spin_mode && aim_delta_deg > 18.5) {
          res.bound_violations++;
        }
        if (aim_delta_deg < 0.5) {
          res.dead_center_frames++;
        }

        const auto now_armors = targets.front().armor_xyza_list();
        if (aim_id >= 0 && aim_id < static_cast<int>(now_armors.size())) {
          const double now_delta = tools::limit_rad(now_armors[aim_id][3] - center_yaw);
          const double aim_delta = tools::limit_rad(aimer.debug_aim_point.xyza[3] - center_yaw);
          if (std::abs(now_delta) < 1.2 && std::abs(aim_delta) < 1.2) {
            res.aimed_plate_lead_checks++;
            if (omega_true < 0.0 && aimer.debug_aim_point.xyza.y() > now_armors[aim_id].y()) {
              res.aimed_plate_lead_ok++;
            } else if (omega_true > 0.0 && aimer.debug_aim_point.xyza.y() < now_armors[aim_id].y()) {
              res.aimed_plate_lead_ok++;
            }
          }
        }

        if (sel_info.selected_observation_available &&
            aim_id == sel_info.confirmed_armor_id &&
            std::isfinite(sel_info.selected_observation_world_y))
        {
          res.same_plate_checks++;
          if (omega_true < 0.0) {
            if (aimer.debug_aim_point.xyza.y() > sel_info.selected_observation_world_y) {
              res.same_plate_lead_ok++;
            }
          } else if (omega_true > 0.0) {
            if (aimer.debug_aim_point.xyza.y() < sel_info.selected_observation_world_y) {
              res.same_plate_lead_ok++;
            }
          }
        }
      }
    }
  }

  for (std::size_t i = 2; i < cmd_transitions.size(); ++i) {
    const double dt = cmd_transitions[i].first - cmd_transitions[i - 1].first;
    if (dt < 0.25 && cmd_transitions[i].second == cmd_transitions[i - 2].second) {
      res.rapid_bounces_250ms++;
    }
  }
  if (res.warmup_frames > 0) {
    res.omega_mean = omega_sum / res.warmup_frames;
  }
  return res;
}

TEST(InfantryHikConfigSim, InfantryConfigsMatchAndFlattenProperly)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_hik_v3_lite.yaml"));
  TempFlattenedYaml nx_flat(repo_config_path("live_hik_v3_lite.yaml"));

  const YAML::Node pc = YAML::LoadFile(pc_flat.path);
  const YAML::Node nx = YAML::LoadFile(nx_flat.path);

  const std::vector<std::string> shared_str_keys{
    "enemy_color", "tracker_association_mode"};
  for (const auto & key : shared_str_keys) {
    EXPECT_EQ(pc[key].as<std::string>(), nx[key].as<std::string>()) << "key=" << key;
  }

  const std::vector<std::string> shared_double_keys{
    "ekf_process_noise_xy",
    "ekf_process_noise_yaw",
    "ekf_process_noise_z",
    "comming_angle",
    "leaving_angle",
    "high_speed_delay_time",
    "low_speed_delay_time",
    "spin_enter_speed",
    "spin_exit_speed",
    "window_hysteresis",
    "preaim_window_deg",
    "degraded_angle_speed",
    "tracker_assoc_gate_chi2",
    "yaw_offset",
    "pitch_offset"};
  for (const auto & key : shared_double_keys) {
    EXPECT_DOUBLE_EQ(pc[key].as<double>(), nx[key].as<double>()) << "key=" << key;
  }

  EXPECT_EQ(pc["tracker_association_mode"].as<std::string>(), "mahalanobis");
  EXPECT_DOUBLE_EQ(pc["tracker_assoc_gate_chi2"].as<double>(), 18.5);
  EXPECT_DOUBLE_EQ(pc["ekf_process_noise_yaw"].as<double>(), 80.0);
  EXPECT_DOUBLE_EQ(pc["ekf_process_noise_xy"].as<double>(), 12.0);
  EXPECT_DOUBLE_EQ(pc["ekf_process_noise_z"].as<double>(), 0.05);
  EXPECT_DOUBLE_EQ(pc["comming_angle"].as<double>(), 72.0);
  EXPECT_DOUBLE_EQ(pc["leaving_angle"].as<double>(), 18.0);
  EXPECT_DOUBLE_EQ(pc["spin_enter_speed"].as<double>(), 2.0);
  EXPECT_DOUBLE_EQ(pc["spin_exit_speed"].as<double>(), 0.9);
  EXPECT_DOUBLE_EQ(pc["window_hysteresis"].as<double>(), 0.2);
  EXPECT_TRUE(pc["attack_preaim"].as<bool>());
  EXPECT_TRUE(nx["attack_preaim"].as<bool>());
  EXPECT_DOUBLE_EQ(pc["preaim_window_deg"].as<double>(), 18.0);
  EXPECT_DOUBLE_EQ(pc["degraded_angle_speed"].as<double>(), 5.0);
  EXPECT_EQ(pc["target_switch_confirm_frames"].as<int>(), 1);
  EXPECT_EQ(nx["target_switch_confirm_frames"].as<int>(), 1);
  EXPECT_NEAR(pc["camera_matrix"][0].as<double>(), 1782.44602, 1e-4);
  EXPECT_NEAR(nx["camera_matrix"][0].as<double>(), 1782.44602, 1e-4);

  std::cout << "[SIM] ConfigParity: PASS (PC & NX YAML flattened identically)\n";
}

TEST(InfantryHikConfigSim, StaticTargetStableAndAccurate)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_hik_v3_lite.yaml"));
  Solver solver(pc_flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());
  Tracker tracker(pc_flat.path, solver, TrackingFrame::aim_world);
  Aimer aimer(pc_flat.path);

  std::mt19937 rng(42);
  const auto t0 = std::chrono::steady_clock::now();
  const double expected_yaw_rad = 1.0 * kPi / 180.0;  // yaw_offset_deg = 1.0

  int checked = 0;
  int last_id = -1;
  int id_switches = 0;
  double max_abs_omega = 0.0;
  double max_abs_yaw_err_deg = 0.0;

  for (int f = 0; f < 200; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    auto armors = synthesize_hik_frame(solver, 0.0, rng, 0.35);
    std::list<Target> targets = tracker.track(armors, t, true);
    if (targets.empty()) {
      continue;
    }
    const io::Command cmd = aimer.aim(targets, t, kBulletSpeedMps, false);
    if (f >= 50) {
      checked++;
      EXPECT_FALSE(aimer.debug_spin_mode);
      max_abs_omega = std::max(max_abs_omega, std::abs(targets.front().ekf_x()[7]));
      if (cmd.control && aimer.debug_aim_point.valid) {
        if (last_id >= 0 && aimer.debug_aim_point.armor_id != last_id) {
          id_switches++;
        }
        last_id = aimer.debug_aim_point.armor_id;
        const double yaw_err_deg =
          std::abs(tools::limit_rad(cmd.yaw - expected_yaw_rad)) * 180.0 / kPi;
        max_abs_yaw_err_deg = std::max(max_abs_yaw_err_deg, yaw_err_deg);
      }
    }
  }

  std::cout << "[SIM] Static (0 rad/s): checked=" << checked
            << ", max|omega|=" << max_abs_omega
            << " rad/s, switches=" << id_switches
            << ", max_yaw_err=" << max_abs_yaw_err_deg << " deg\n";

  EXPECT_GE(checked, 140);
  EXPECT_LT(max_abs_omega, 0.25);
  EXPECT_EQ(id_switches, 0);
  EXPECT_LT(max_abs_yaw_err_deg, 0.5);
}

TEST(InfantryHikConfigSim, ClockwiseSpinConvergesLeadsLeftPreaimsWithoutBounce)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_hik_v3_lite.yaml"));
  const auto res = run_spin_simulation(pc_flat.path, -3.0, 300, 0.5, 101);

  std::cout << "[SIM] CW (-3.0 rad/s): converge_t=" << res.first_spin_converge_s
            << "s, omega=[" << res.omega_min << ", " << res.omega_max
            << "] mean=" << res.omega_mean
            << ", spin_mode=" << res.spin_mode_frames << "/" << res.warmup_frames
            << ", det2_dual=" << res.det2_dual_updated << "/" << res.det2_frames
            << ", bounces=" << res.rapid_bounces_250ms
            << ", max_delta=" << res.max_abs_delta_deg << " deg"
            << ", lead_left=" << res.same_plate_lead_ok << "/" << res.same_plate_checks << "\n";

  ASSERT_GT(res.first_spin_converge_s, 0.0);
  EXPECT_LE(res.first_spin_converge_s, 0.45);
  EXPECT_GE(res.spin_mode_frames, static_cast<int>(res.warmup_frames * 0.90));
  ASSERT_GT(res.det2_frames, 20);
  EXPECT_GE(res.det2_dual_updated, static_cast<int>(res.det2_frames * 0.95));
  EXPECT_EQ(res.rapid_bounces_250ms, 0);
  EXPECT_EQ(res.bound_violations, 0);
  EXPECT_GT(res.aimed_plate_lead_checks, 50);
  EXPECT_EQ(res.aimed_plate_lead_ok, res.aimed_plate_lead_checks);
  EXPECT_EQ(res.same_plate_lead_ok, res.same_plate_checks);
}

TEST(InfantryHikConfigSim, CounterClockwiseSpinSymmetricLeadsRight)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_hik_v3_lite.yaml"));
  const auto res = run_spin_simulation(pc_flat.path, +3.0, 300, 0.5, 202);

  std::cout << "[SIM] CCW (+3.0 rad/s): converge_t=" << res.first_spin_converge_s
            << "s, omega=[" << res.omega_min << ", " << res.omega_max
            << "] mean=" << res.omega_mean
            << ", spin_mode=" << res.spin_mode_frames << "/" << res.warmup_frames
            << ", det2_dual=" << res.det2_dual_updated << "/" << res.det2_frames
            << ", bounces=" << res.rapid_bounces_250ms
            << ", max_delta=" << res.max_abs_delta_deg << " deg"
            << ", lead_right=" << res.aimed_plate_lead_ok << "/" << res.aimed_plate_lead_checks
            << " (same_plate=" << res.same_plate_lead_ok << "/" << res.same_plate_checks << ")\n";

  ASSERT_GT(res.first_spin_converge_s, 0.0);
  EXPECT_LE(res.first_spin_converge_s, 0.45);
  EXPECT_GE(res.spin_mode_frames, static_cast<int>(res.warmup_frames * 0.90));
  ASSERT_GT(res.det2_frames, 20);
  EXPECT_GE(res.det2_dual_updated, static_cast<int>(res.det2_frames * 0.95));
  EXPECT_EQ(res.rapid_bounces_250ms, 0);
  EXPECT_EQ(res.bound_violations, 0);
  EXPECT_GT(res.aimed_plate_lead_checks, 50);
  EXPECT_EQ(res.aimed_plate_lead_ok, res.aimed_plate_lead_checks);
  EXPECT_EQ(res.same_plate_lead_ok, res.same_plate_checks);
}

TEST(InfantryHikConfigSim, HighSpeedSpinDegradesToDeadCenterLock)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_hik_v3_lite.yaml"));
  const auto res = run_spin_simulation(pc_flat.path, -6.5, 300, 0.6, 303);

  std::cout << "[SIM] HighSpeed (-6.5 rad/s): converge_t=" << res.first_spin_converge_s
            << "s, omega_mean=" << res.omega_mean
            << ", dead_center=" << res.dead_center_frames << "/" << res.warmup_frames
            << ", max_delta=" << res.max_abs_delta_deg << " deg"
            << ", bounces=" << res.rapid_bounces_250ms << "\n";

  EXPECT_LE(res.omega_mean, -5.2);
  EXPECT_GE(res.dead_center_frames, static_cast<int>(res.warmup_frames * 0.95));
  EXPECT_EQ(res.rapid_bounces_250ms, 0);
}

TEST(InfantryHikConfigSim, SuddenOmegaDipAfterSwitchDoesNotBounceBack)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_hik_v3_lite.yaml"));
  Aimer aimer(pc_flat.path);

  const auto t0 = std::chrono::steady_clock::now();
  std::optional<int> id_before_switch;
  std::optional<int> id_after_switch;

  // Build Target using real Armor updates so jumped==true cleanly
  Solver solver(pc_flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());
  Tracker tracker(pc_flat.path, solver, TrackingFrame::aim_world);
  std::mt19937 rng(77);

  int step = 0;
  for (; step < 150; ++step) {
    const auto t = t0 + std::chrono::milliseconds(step * 10);
    auto armors = synthesize_hik_frame(solver, +3.0 * (step * 0.01), rng, 0.0);
    auto targets = tracker.track(armors, t, true);
    if (targets.empty()) continue;
    const auto cmd = aimer.aim(targets, t, kBulletSpeedMps, false);
    if (!cmd.control || !aimer.debug_aim_point.valid || !aimer.debug_spin_mode) continue;

    if (!id_before_switch.has_value()) {
      id_before_switch = aimer.debug_aim_point.armor_id;
    } else if (aimer.debug_aim_point.armor_id != *id_before_switch) {
      id_after_switch = aimer.debug_aim_point.armor_id;
      break;
    }
  }
  ASSERT_TRUE(id_before_switch.has_value());
  ASSERT_TRUE(id_after_switch.has_value());

  // Phase 2: immediately inject 100ms of slower omega (+1.8 rad/s) while stepping backward slightly
  // to stress the exact boundary dip seen in live logs (omega dip pulling old plate inside 18 deg)
  int bounce_count = 0;
  for (int k = 1; k <= 10; ++k) {
    const auto t = t0 + std::chrono::milliseconds((step + k) * 10);
    // Replay slightly slower rotation from switch angle
    const double slow_theta = +3.0 * (step * 0.01) + 1.8 * (k * 0.01);
    auto armors = synthesize_hik_frame(solver, slow_theta, rng, 0.0);
    auto targets = tracker.track(armors, t, true);
    ASSERT_FALSE(targets.empty());
    const auto cmd = aimer.aim(targets, t, kBulletSpeedMps, false);
    ASSERT_TRUE(cmd.control && aimer.debug_aim_point.valid);
    if (aimer.debug_aim_point.armor_id == *id_before_switch) {
      bounce_count++;
    }
  }

  std::cout << "[SIM] PostSwitchDip: switched " << *id_before_switch << " -> " << *id_after_switch
            << " at step=" << step << ", bounce_back_count=" << bounce_count << "\n";
  EXPECT_EQ(bounce_count, 0);
}

TEST(InfantryHikConfigSim, Mer131ConfigsMatchAndHaveZeroYawOffset)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_mer131_v3_lite.yaml"));
  TempFlattenedYaml nx_flat(repo_config_path("live_mer131_v3_lite.yaml"));

  const YAML::Node pc = YAML::LoadFile(pc_flat.path);
  const YAML::Node nx = YAML::LoadFile(nx_flat.path);

  const std::vector<std::string> shared_double_keys{
    "ekf_process_noise_xy",
    "ekf_process_noise_yaw",
    "ekf_process_noise_z",
    "comming_angle",
    "leaving_angle",
    "high_speed_delay_time",
    "low_speed_delay_time",
    "spin_enter_speed",
    "spin_exit_speed",
    "window_hysteresis",
    "preaim_window_deg",
    "degraded_angle_speed",
    "tracker_assoc_gate_chi2",
    "yaw_offset",
    "pitch_offset"};
  for (const auto & key : shared_double_keys) {
    EXPECT_DOUBLE_EQ(pc[key].as<double>(), nx[key].as<double>()) << "key=" << key;
  }

  EXPECT_DOUBLE_EQ(pc["yaw_offset"].as<double>(), 0.5);
  EXPECT_DOUBLE_EQ(nx["yaw_offset"].as<double>(), 0.5);
  EXPECT_DOUBLE_EQ(pc["pitch_offset"].as<double>(), 0.95);
  EXPECT_DOUBLE_EQ(nx["pitch_offset"].as<double>(), 0.95);
  ASSERT_EQ(pc["t_camera2gimbal"].size(), 3u);
  ASSERT_EQ(nx["t_camera2gimbal"].size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(pc["t_camera2gimbal"][i].as<double>(), nx["t_camera2gimbal"][i].as<double>());
  }
  EXPECT_DOUBLE_EQ(pc["t_camera2gimbal"][0].as<double>(), 0.0);
  EXPECT_DOUBLE_EQ(pc["t_camera2gimbal"][1].as<double>(), -0.07);
  EXPECT_DOUBLE_EQ(pc["t_camera2gimbal"][2].as<double>(), 0.0);
  EXPECT_DOUBLE_EQ(pc["ekf_process_noise_xy"].as<double>(), 28.0);
  EXPECT_DOUBLE_EQ(nx["ekf_process_noise_xy"].as<double>(), 28.0);
  EXPECT_DOUBLE_EQ(pc["ekf_process_noise_yaw"].as<double>(), 30.0);
  EXPECT_DOUBLE_EQ(nx["ekf_process_noise_yaw"].as<double>(), 30.0);
  EXPECT_DOUBLE_EQ(pc["leaving_angle"].as<double>(), 26.0);
  EXPECT_DOUBLE_EQ(nx["leaving_angle"].as<double>(), 26.0);
  EXPECT_DOUBLE_EQ(pc["preaim_window_deg"].as<double>(), 24.0);
  EXPECT_DOUBLE_EQ(nx["preaim_window_deg"].as<double>(), 24.0);
  EXPECT_DOUBLE_EQ(pc["high_speed_delay_time"].as<double>(), 0.050);
  EXPECT_DOUBLE_EQ(nx["high_speed_delay_time"].as<double>(), 0.050);
  EXPECT_DOUBLE_EQ(pc["fire_shoot_delay_s"].as<double>(), 0.055);
  EXPECT_DOUBLE_EQ(nx["fire_shoot_delay_s"].as<double>(), 0.055);
  const YAML::Node pc_raw = YAML::LoadFile(repo_config_path("pc_live_mer131_v3_lite.yaml"));
  const YAML::Node nx_raw = YAML::LoadFile(repo_config_path("live_mer131_v3_lite.yaml"));
  EXPECT_DOUBLE_EQ(
    pc_raw["fire"]["yaw_tolerance_deg"].as<double>(),
    nx_raw["fire"]["yaw_tolerance_deg"].as<double>());
  EXPECT_DOUBLE_EQ(pc_raw["fire"]["yaw_tolerance_deg"].as<double>(), 1.4);
  EXPECT_DOUBLE_EQ(
    pc_raw["fire"]["yaw_tolerance_m"].as<double>(),
    nx_raw["fire"]["yaw_tolerance_m"].as<double>());
  EXPECT_DOUBLE_EQ(
    pc_raw["fire"]["tolerance_max_distance_m"].as<double>(),
    nx_raw["fire"]["tolerance_max_distance_m"].as<double>());
  EXPECT_DOUBLE_EQ(pc_raw["fire"]["yaw_tolerance_m"].as<double>(), 0.07);
  EXPECT_DOUBLE_EQ(pc_raw["fire"]["tolerance_max_distance_m"].as<double>(), 5.0);
  EXPECT_DOUBLE_EQ(
    pc_raw["fire"]["pitch_tolerance_deg"].as<double>(),
    nx_raw["fire"]["pitch_tolerance_deg"].as<double>());
  EXPECT_DOUBLE_EQ(pc_raw["fire"]["pitch_tolerance_deg"].as<double>(), 1.2);
  EXPECT_DOUBLE_EQ(nx_raw["fire"]["pitch_tolerance_deg"].as<double>(), 1.2);
  EXPECT_DOUBLE_EQ(
    pc_raw["serial"]["aim_pitch_min_deg"].as<double>(),
    nx_raw["serial"]["aim_pitch_min_deg"].as<double>());
  EXPECT_DOUBLE_EQ(
    pc_raw["serial"]["aim_pitch_max_deg"].as<double>(),
    nx_raw["serial"]["aim_pitch_max_deg"].as<double>());
  EXPECT_DOUBLE_EQ(pc_raw["serial"]["aim_pitch_min_deg"].as<double>(), -16.0);
  EXPECT_DOUBLE_EQ(pc_raw["serial"]["aim_pitch_max_deg"].as<double>(), 19.0);
  EXPECT_DOUBLE_EQ(pc_raw["serial"]["aim_slew_yaw_dps"].as<double>(), 180.0);
  EXPECT_DOUBLE_EQ(nx_raw["serial"]["aim_slew_yaw_dps"].as<double>(), 180.0);
  EXPECT_NEAR(pc["camera_matrix"][0].as<double>(), 1308.27854, 1e-4);
  EXPECT_NEAR(nx["camera_matrix"][0].as<double>(), 1308.27854, 1e-4);
  EXPECT_NEAR(pc["camera_matrix"][2].as<double>(), 303.15080, 1e-4);
  EXPECT_NEAR(nx["camera_matrix"][2].as<double>(), 303.15080, 1e-4);
  EXPECT_NEAR(pc["distort_coeffs"][0].as<double>(), -0.088388, 1e-6);
  EXPECT_NEAR(nx["distort_coeffs"][0].as<double>(), -0.088388, 1e-6);
  EXPECT_EQ(pc["attack_preaim"].as<bool>(), nx["attack_preaim"].as<bool>());
}

TEST(InfantryHikConfigSim, ImpactTimeRankingReleasesExitingArmorBeforeFlyTimeOvershoot)
{
  TempFlattenedYaml pc_flat(repo_config_path("pc_live_mer131_v3_lite.yaml"));
  const double high_speed_delay_s =
    YAML::LoadFile(pc_flat.path)["high_speed_delay_time"].as<double>();
  Aimer aimer(pc_flat.path);

  // Target at d=4.3m, omega=-3.0 rad/s (CW), bullet_speed=15.5 m/s (fly_time ~0.28s, ~48 deg).
  // At t0: armor 0 is at +10 deg (still inside [-18, +72] at future=t0+0.06s),
  // but at impact time (t0 + 0.06s + 0.28s) armor 0 is at ~-48 deg (well past -18 deg leaving_angle),
  // while armor 1 (+90 deg ahead) is at ~+42 deg (inside [-18, +72]).
  // Aimer must rank and select armor 1 at impact time rather than holding armor 0 at -18 deg.
  const double start_angle = 10.0 * kPi / 180.0;
  Target target(4.3, -3.0, 0.22, 0.0);
  // Set phase (ekf_.x[6]) to +10 deg and mark jumped=true so spin logic engages.
  // Target(x, vyaw, radius, h) initializes x[0]=x, x[6]=0, x[7]=vyaw.
  // Advance slightly or construct via predict? Let's use predict(-start_angle / -3.0)?
  // Better: run 100ms of synthetic frames or step Target from angle=start_angle.
  // Since Target(4.3, -3.0, ...) starts at x[6]=0, at dt = (start_angle / -3.0) it would be negative;
  // instead, advance by (2*pi - start_angle) / 3.0? No, 3.0 rad/s * 0.01s = 0.03 rad/step.
  // Even simpler: Target::Target(x, vyaw, radius, h) has x[6]=0; at t0 + 0.01s*k, x[6] = -3.0*dt.
  // After 110 frames at -3.0 rad/s, armor 1 (at +90 deg) or armor 3 (at +270 deg = -90 deg)
  // will pass +10 deg! Let's just use Solver+Tracker to produce a clean jumped Target at 4.3m.
  Solver solver(pc_flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());
  Tracker tracker(pc_flat.path, solver, TrackingFrame::aim_world);
  std::mt19937 rng(123);
  const auto t0 = std::chrono::steady_clock::now();

  bool checked_release = false;
  for (int f = 0; f < 150; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    const double theta = -3.0 * (f * 0.01);
    std::list<Armor> armors;
    for (int i = 0; i < 4; ++i) {
      const double angle = tools::limit_rad(theta + i * (kPi / 2.0));
      if (std::abs(angle) >= kMaxVisibleFaceRad) continue;
      const Eigen::Vector3d xyz{
        4.3 - 0.22 * std::cos(angle),
        0.0 - 0.22 * std::sin(angle),
        0.0};
      auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::three);
      if (kps.size() != 4) continue;
      const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
      if (box.width <= 0 || box.height <= 0) continue;
      Armor armor(kThreeBlueSmallClassId, 0.92f, box, std::move(kps));
      armor.center_norm = cv::Point2f(armor.center.x / 640.0f, armor.center.y / 640.0f);
      armors.push_back(std::move(armor));
    }
    auto targets = tracker.track(armors, t, true);
    if (targets.empty()) continue;
    const auto cmd = aimer.aim(targets, t, kBulletSpeedMps, false);
    if (f < 50 || !cmd.control || !aimer.debug_aim_point.valid || !aimer.debug_spin_mode) {
      continue;
    }

    // At impact time, the selected armor's true angle (without preaim clamp) must not be
    // deeper than -leaving_angle (-18 deg). Specifically, the aimed point's delta must not
    // be stuck at -18 deg on an armor that has already rotated past -25 deg at impact time.
    const auto ekf_x = targets.front().ekf_x();
    const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
    const double impact_dt = high_speed_delay_s + aimer.debug_aim_point.fly_time;
    const int aim_id = aimer.debug_aim_point.armor_id;
    const double raw_impact_angle =
      tools::limit_rad(ekf_x[6] + ekf_x[7] * impact_dt + aim_id * (kPi / 2.0));
    const double raw_impact_delta_deg =
      tools::limit_rad(raw_impact_angle - center_yaw) * 180.0 / kPi;
    EXPECT_GE(raw_impact_delta_deg, -30.0)
      << "frame=" << f << ", aim_id=" << aim_id;
    checked_release = true;
  }
  EXPECT_TRUE(checked_release);
  (void)start_angle;
}

TEST(InfantryHikConfigSim, BridgeSpinModeSwitchesWithoutJumpGateUsingMer131Config)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();

  int spin_frames = 0;
  int jump_gate_blocks = 0;
  int cmd_switches = 0;
  int last_cmd_id = -1;
  double omega_min = 0.0;
  double omega_max = 0.0;
  double omega_sum = 0.0;
  int omega_count = 0;

  for (int f = 0; f < 250; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    const double theta = -2.8 * (f * 0.01);

    std::vector<sf2::vision::Detection2D> detections;
    for (int i = 0; i < 4; ++i) {
      const double angle = tools::limit_rad(theta + i * (kPi / 2.0));
      if (std::abs(angle) >= kMaxVisibleFaceRad) continue;
      const Eigen::Vector3d xyz{
        4.2 - 0.22 * std::cos(angle),
        0.0 - 0.22 * std::sin(angle),
        0.0};
      auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::three);
      if (kps.size() != 4) continue;
      const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
      if (box.width <= 0 || box.height <= 0) continue;

      sf2::vision::Detection2D det;
      det.bbox = box;
      det.has_corners = true;
      for (std::size_t k = 0; k < 4; ++k) {
        det.corners[k] = kps[k];
      }
      det.confidence = 0.92f;
      det.color_id = 0;  // blue
      det.num_id = 3;    // three
      detections.push_back(det);
    }

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, detections, t, kBulletSpeedMps, false);

    if (f >= 60) {
      if (result.spin_mode) {
        spin_frames++;
      }
      if (result.aim_block_reason == "jump_gate") {
        jump_gate_blocks++;
      }
      if (result.aim_valid) {
        if (last_cmd_id >= 0 && result.aim_command_armor_id != last_cmd_id) {
          cmd_switches++;
        }
        last_cmd_id = result.aim_command_armor_id;
      }
      if (omega_count == 0) {
        omega_min = omega_max = result.target_angular_speed_rad_s;
      } else {
        omega_min = std::min(omega_min, result.target_angular_speed_rad_s);
        omega_max = std::max(omega_max, result.target_angular_speed_rad_s);
      }
      omega_sum += result.target_angular_speed_rad_s;
      omega_count++;
    }
  }

  ASSERT_GT(omega_count, 0);
  const double omega_mean = omega_sum / omega_count;
  std::cout << "[SIM] BridgeSpin (-2.8 rad/s): spin_frames=" << spin_frames
            << ", switches=" << cmd_switches
            << ", jump_gate_blocks=" << jump_gate_blocks
            << ", omega=[" << omega_min << ", " << omega_max << "] mean=" << omega_mean << "\n";

  EXPECT_GE(spin_frames, 150);
  EXPECT_GE(cmd_switches, 3);
  EXPECT_EQ(jump_gate_blocks, 0);
  EXPECT_GE(omega_mean, -3.2);
  EXPECT_LE(omega_mean, -2.4);
  EXPECT_LT(omega_max - omega_min, 1.0);
}

TEST(InfantryHikConfigSim, Mer131StaticTargetNoLockOnSlamOrHunting)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();
  std::mt19937 rng(2026);
  std::normal_distribution<double> noise_dist(0.0, 0.5);

  double max_lockon_yaw_err_deg = 0.0;
  double max_steady_yaw_err_deg = 0.0;
  int lockon_checked = 0;
  int steady_checked = 0;

  for (int f = 0; f < 150; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    std::vector<sf2::vision::Detection2D> detections;
    const Eigen::Vector3d xyz{4.0 - 0.22, 0.0, 0.0};
    auto kps = solver.reproject_armor(xyz, 0.0, ArmorType::small, ArmorName::three);
    ASSERT_EQ(kps.size(), 4u);
    for (auto & pt : kps) {
      pt.x += static_cast<float>(noise_dist(rng));
      pt.y += static_cast<float>(noise_dist(rng));
    }
    const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
    sf2::vision::Detection2D det;
    det.bbox = box;
    det.has_corners = true;
    for (std::size_t k = 0; k < 4; ++k) {
      det.corners[k] = kps[k];
    }
    det.confidence = 0.92f;
    det.color_id = 0;
    det.num_id = 3;
    detections.push_back(det);

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, detections, t, kBulletSpeedMps, false);
    if (!result.aim_valid || !result.absolute_reference.has_value()) {
      continue;
    }

    const double expected_yaw_rad = 0.5 * kPi / 180.0;
    const double yaw_err_deg =
      std::abs(tools::limit_rad(result.absolute_reference->yaw_rad - expected_yaw_rad)) * 180.0 / kPi;
    if (f >= 2) {
      lockon_checked++;
      max_lockon_yaw_err_deg = std::max(max_lockon_yaw_err_deg, yaw_err_deg);
    }
    if (f >= 20) {
      steady_checked++;
      max_steady_yaw_err_deg = std::max(max_steady_yaw_err_deg, yaw_err_deg);
      EXPECT_FALSE(result.spin_mode);
    }
  }

  std::cout << "[SIM] Mer131Static: lockon_max_err=" << max_lockon_yaw_err_deg
            << " deg, steady_max_err=" << max_steady_yaw_err_deg << " deg\n";
  EXPECT_GE(lockon_checked, 140);
  EXPECT_GE(steady_checked, 125);
  EXPECT_LT(max_lockon_yaw_err_deg, 0.8);
  EXPECT_LT(max_steady_yaw_err_deg, 0.35);
}

TEST(InfantryHikConfigSim, Mer131TranslationalBrakeSettlesQuicklyWithoutGateReject)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();

  int gate_rejects = 0;
  int post_brake_checked = 0;
  double max_post_brake_err_deg = 0.0;

  for (int f = 0; f < 180; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    // Move left (+y) at 1.0 m/s for 1.0s (y: -0.45m -> +0.55m), then brake to 0 for 0.8s.
    const double y_center = (f < 100) ? (-0.45 + 1.0 * (f * 0.01)) : 0.55;
    const Eigen::Vector3d armor_xyz{4.3 - 0.22, y_center, 0.0};
    auto kps = solver.reproject_armor(armor_xyz, 0.0, ArmorType::small, ArmorName::three);
    ASSERT_EQ(kps.size(), 4u);

    const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
    ASSERT_GT(box.width, 0);
    ASSERT_GT(box.height, 0);

    sf2::vision::Detection2D det;
    det.bbox = box;
    det.has_corners = true;
    for (std::size_t k = 0; k < 4; ++k) {
      det.corners[k] = kps[k];
    }
    det.confidence = 0.92f;
    det.color_id = 0;
    det.num_id = 3;

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, {det}, t, 23.0, false);

    if (f >= 5 && result.tracker_state == "tracking" && !result.assoc_gate_pass) {
      gate_rejects++;
    }
    if (f >= 150 && result.aim_valid && result.absolute_reference.has_value()) {
      const double expected_yaw_rad =
        tools::limit_rad(std::atan2(armor_xyz.y(), armor_xyz.x()) + 0.5 * kPi / 180.0);
      const double err_deg =
        std::abs(tools::limit_rad(result.absolute_reference->yaw_rad - expected_yaw_rad)) *
        180.0 / kPi;
      max_post_brake_err_deg = std::max(max_post_brake_err_deg, err_deg);
      post_brake_checked++;
    }
  }

  std::cout << "[SIM] Mer131Brake: gate_rejects=" << gate_rejects
            << ", post_brake_max_err=" << max_post_brake_err_deg << " deg\n";
  EXPECT_EQ(gate_rejects, 0);
  EXPECT_GE(post_brake_checked, 25);
  EXPECT_LT(max_post_brake_err_deg, 0.6);
}

TEST(InfantryHikConfigSim, Mer131SpinWithObliquePnpBiasDoesNotDriftCenterOrBreatheOmega)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();

  constexpr double kCenterX = 3.1;
  constexpr double kRadius = 0.203;
  constexpr double kOmegaRadS = -2.71;
  constexpr double kMaxObliqueFaceRad = 52.0 * kPi / 180.0;

  int spin_frames = 0;
  int cmd_switches = 0;
  int fire_inhibited_frames = 0;
  int fire_allowed_frames = 0;
  int last_cmd_id = -1;
  double omega_min = std::numeric_limits<double>::infinity();
  double omega_max = -std::numeric_limits<double>::infinity();
  double omega_sum = 0.0;
  int omega_count = 0;
  double ref_yaw_min_deg = std::numeric_limits<double>::infinity();
  double ref_yaw_max_deg = -std::numeric_limits<double>::infinity();
  double max_center_y_err_m = 0.0;
  double max_center_x_err_m = 0.0;

  for (int f = 0; f < 280; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    const double theta = kOmegaRadS * (f * 0.01);

    std::vector<sf2::vision::Detection2D> detections;
    for (int i = 0; i < 4; ++i) {
      const double angle = tools::limit_rad(theta + i * (kPi / 2.0));
      if (std::abs(angle) >= kMaxObliqueFaceRad) continue;
      const Eigen::Vector3d xyz{
        kCenterX - kRadius * std::cos(angle),
        0.0 - kRadius * std::sin(angle),
        0.0};
      auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::three);
      if (kps.size() != 4) continue;

      // Induce realistic oblique corner shrinkage -> +35~50cm PnP distance overestimation.
      cv::Point2f center_px(0.0f, 0.0f);
      for (const auto & pt : kps) {
        center_px += pt;
      }
      center_px *= 0.25f;
      const float scale = static_cast<float>(1.0 - 0.12 * std::sin(angle) * std::sin(angle));
      for (auto & pt : kps) {
        pt = center_px + (pt - center_px) * scale;
      }

      const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
      if (box.width <= 0 || box.height <= 0) continue;

      sf2::vision::Detection2D det;
      det.bbox = box;
      det.has_corners = true;
      for (std::size_t k = 0; k < 4; ++k) {
        det.corners[k] = kps[k];
      }
      det.confidence = 0.92f;
      det.color_id = 0;  // blue
      det.num_id = 3;    // three
      detections.push_back(det);
    }

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, detections, t, 23.0, false);

    if (f >= 100 && !result.targets.empty()) {
      const auto ekf_x = result.targets.front().ekf_x();
      max_center_x_err_m = std::max(max_center_x_err_m, std::abs(ekf_x[0] - kCenterX));
      max_center_y_err_m = std::max(max_center_y_err_m, std::abs(ekf_x[2]));

      if (result.spin_mode) {
        spin_frames++;
        if (result.fire_inhibited) {
          fire_inhibited_frames++;
        } else {
          fire_allowed_frames++;
        }
      }
      if (result.aim_valid && result.absolute_reference.has_value()) {
        if (last_cmd_id >= 0 && result.aim_command_armor_id != last_cmd_id) {
          cmd_switches++;
        }
        last_cmd_id = result.aim_command_armor_id;
        const double ref_yaw_deg = tools::limit_rad(result.absolute_reference->yaw_rad) * 180.0 / kPi;
        ref_yaw_min_deg = std::min(ref_yaw_min_deg, ref_yaw_deg);
        ref_yaw_max_deg = std::max(ref_yaw_max_deg, ref_yaw_deg);
      }

      omega_min = std::min(omega_min, result.target_angular_speed_rad_s);
      omega_max = std::max(omega_max, result.target_angular_speed_rad_s);
      omega_sum += result.target_angular_speed_rad_s;
      omega_count++;
    }
  }

  ASSERT_GT(omega_count, 0);
  const double omega_mean = omega_sum / omega_count;
  const double ref_yaw_span_deg = ref_yaw_max_deg - ref_yaw_min_deg;
  std::cout << "[SIM] Mer131ObliqueSpin: spin_frames=" << spin_frames
            << ", switches=" << cmd_switches
            << ", fire_allowed=" << fire_allowed_frames
            << ", fire_inhibited=" << fire_inhibited_frames
            << ", omega=[" << omega_min << ", " << omega_max << "] mean=" << omega_mean
            << ", max_cx_err=" << max_center_x_err_m
            << ", max_cy_err=" << max_center_y_err_m
            << ", ref_yaw_span=" << ref_yaw_span_deg << " deg\n";

  EXPECT_GE(spin_frames, 160);
  EXPECT_GE(cmd_switches, 2);
  EXPECT_GE(fire_inhibited_frames, 20);
  EXPECT_GE(fire_allowed_frames, 70);
  EXPECT_LT(omega_max - omega_min, 0.6);
  EXPECT_GE(omega_mean, -3.0);
  EXPECT_LE(omega_mean, -2.4);
  EXPECT_LT(max_center_y_err_m, 0.08);
  EXPECT_LT(ref_yaw_span_deg, 4.2);
}

TEST(InfantryHikConfigSim, Mer131SpinAcquisitionFromRestWithBriefTempLostLocksSpinQuickly)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();

  constexpr double kCenterX = 3.1;
  constexpr double kRadius = 0.203;
  constexpr double kOmegaRadS = 2.7;
  constexpr double kMaxVisibleRad = 52.0 * kPi / 180.0;
  constexpr double kDropoutTriggerRad = 47.0 * kPi / 180.0;

  int first_spin_frame = -1;
  int spin_frames_after_lock = 0;
  double omega_sum = 0.0;
  int omega_count = 0;
  int dropout_remaining = 0;
  bool was_near_exit = false;

  for (int f = 0; f < 250; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    const double theta = (f < 30) ? 0.0 : kOmegaRadS * ((f - 30) * 0.01);

    // Trigger a 3-frame temp_lost dropout when a front armor approaches plate handoff.
    bool near_exit_now = false;
    for (int i = 0; i < 4; ++i) {
      const double angle = std::abs(tools::limit_rad(theta + i * (kPi / 2.0)));
      if (angle > kDropoutTriggerRad && angle < kMaxVisibleRad) {
        near_exit_now = true;
      }
    }
    if (f >= 30 && near_exit_now && !was_near_exit) {
      dropout_remaining = 3;
    }
    was_near_exit = near_exit_now;

    std::vector<sf2::vision::Detection2D> detections;
    if (dropout_remaining > 0) {
      --dropout_remaining;
    } else {
      for (int i = 0; i < 4; ++i) {
        const double angle = tools::limit_rad(theta + i * (kPi / 2.0));
        if (std::abs(angle) >= kMaxVisibleRad) continue;
        const Eigen::Vector3d xyz{
          kCenterX - kRadius * std::cos(angle),
          0.0 - kRadius * std::sin(angle),
          0.0};
        auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::three);
        if (kps.size() != 4) continue;
        const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
        if (box.width <= 0 || box.height <= 0) continue;

        sf2::vision::Detection2D det;
        det.bbox = box;
        det.has_corners = true;
        for (std::size_t k = 0; k < 4; ++k) {
          det.corners[k] = kps[k];
        }
        det.confidence = 0.92f;
        det.color_id = 0;
        det.num_id = 3;
        detections.push_back(det);
      }
    }

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, detections, t, 23.0, false);

    if (f >= 30 && result.spin_mode) {
      if (first_spin_frame < 0) {
        first_spin_frame = f;
      }
      spin_frames_after_lock++;
      omega_sum += result.target_angular_speed_rad_s;
      omega_count++;
    }
  }

  ASSERT_GT(omega_count, 0);
  const double omega_mean = omega_sum / omega_count;
  std::cout << "[SIM] Mer131SpinAcquire: first_spin_frame=" << first_spin_frame
            << ", spin_frames=" << spin_frames_after_lock
            << ", omega_mean=" << omega_mean << "\n";

  EXPECT_GE(first_spin_frame, 30);
  EXPECT_LE(first_spin_frame, 140);
  EXPECT_GE(spin_frames_after_lock, 80);
  EXPECT_GE(omega_mean, 2.3);
  EXPECT_LE(omega_mean, 3.1);
}

TEST(InfantryHikConfigSim, Mer131SpinFireWindowOpensAtPreaimEntryAndClosesEarlyForCoastDown)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  const double delay_s = YAML::LoadFile(flat.path)["high_speed_delay_time"].as<double>();
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();

  constexpr double kCenterX = 3.1;
  constexpr double kRadius = 0.203;
  constexpr double kOmegaRadS = -2.71;
  constexpr double kMaxVisibleRad = 52.0 * kPi / 180.0;
  constexpr double kBulletSpeed = 23.0;

  int fire_allowed_frames = 0;
  double max_open_delta_deg = -std::numeric_limits<double>::infinity();
  double min_open_delta_deg = std::numeric_limits<double>::infinity();

  for (int f = 0; f < 280; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    const double theta = kOmegaRadS * (f * 0.01);

    std::vector<sf2::vision::Detection2D> detections;
    for (int i = 0; i < 4; ++i) {
      const double angle = tools::limit_rad(theta + i * (kPi / 2.0));
      if (std::abs(angle) >= kMaxVisibleRad) continue;
      const Eigen::Vector3d xyz{
        kCenterX - kRadius * std::cos(angle),
        0.0 - kRadius * std::sin(angle),
        0.0};
      auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::three);
      if (kps.size() != 4) continue;
      const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
      if (box.width <= 0 || box.height <= 0) continue;

      sf2::vision::Detection2D det;
      det.bbox = box;
      det.has_corners = true;
      for (std::size_t k = 0; k < 4; ++k) {
        det.corners[k] = kps[k];
      }
      det.confidence = 0.92f;
      det.color_id = 0;
      det.num_id = 3;
      detections.push_back(det);
    }

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, detections, t, kBulletSpeed, false);

    if (f >= 100 && result.spin_mode && result.aim_valid && !result.fire_inhibited) {
      const double t_impact = f * 0.01 + delay_s + (kCenterX - kRadius) / kBulletSpeed;
      const double theta_impact = kOmegaRadS * t_impact;
      double nearest_angle = 0.0;
      double min_abs = std::numeric_limits<double>::infinity();
      for (int i = 0; i < 4; ++i) {
        const double a = tools::limit_rad(theta_impact + i * (kPi / 2.0));
        if (std::abs(a) < min_abs) {
          min_abs = std::abs(a);
          nearest_angle = a;
        }
      }
      const double delta_deg = nearest_angle * 180.0 / kPi;
      max_open_delta_deg = std::max(max_open_delta_deg, delta_deg);
      min_open_delta_deg = std::min(min_open_delta_deg, delta_deg);
      fire_allowed_frames++;
    }
  }

  std::cout << "[SIM] Mer131SpinFireWindow: fire_allowed=" << fire_allowed_frames
            << ", delta_deg_range=[" << min_open_delta_deg << ", " << max_open_delta_deg << "]\n";

  EXPECT_GE(fire_allowed_frames, 70);
  EXPECT_LE(max_open_delta_deg, 25.5);
  EXPECT_GE(min_open_delta_deg, -20.0);
}

TEST(InfantryHikConfigSim, Mer131NonSpinDualArmorAt45DegDoesNotDeadlockObservedArmorGate)
{
  const std::string cfg_path = repo_config_path("pc_live_mer131_v3_lite.yaml");
  TempFlattenedYaml flat(cfg_path);
  Solver solver(flat.path);
  solver.set_R_gimbal2world(Eigen::Quaterniond::Identity());

  sf2::tracking::AutoAimBridge bridge(cfg_path);
  const cv::Mat frame(640, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto t0 = std::chrono::steady_clock::now();

  constexpr double kCenterX = 2.55;  // ~150 px separation between the two 45-deg plates
  constexpr double kRadius = 0.203;
  constexpr double kTheta = 45.0 * kPi / 180.0;

  int checked = 0;
  int blocked = 0;
  int switches = 0;
  int last_cmd_id = -1;

  for (int f = 0; f < 60; ++f) {
    const auto t = t0 + std::chrono::milliseconds(f * 10);
    std::vector<sf2::vision::Detection2D> detections;
    const int order[2] = {f % 2 == 0 ? 0 : 3, f % 2 == 0 ? 3 : 0};
    for (int idx = 0; idx < 2; ++idx) {
      const int i = order[idx];
      const double angle = tools::limit_rad(kTheta + i * (kPi / 2.0));
      const Eigen::Vector3d xyz{
        kCenterX - kRadius * std::cos(angle),
        0.0 - kRadius * std::sin(angle),
        0.0};
      auto kps = solver.reproject_armor(xyz, angle, ArmorType::small, ArmorName::four);
      ASSERT_EQ(kps.size(), 4u);
      const cv::Rect box = cv::boundingRect(kps) & cv::Rect(0, 0, 640, 640);
      ASSERT_GT(box.width, 0);
      ASSERT_GT(box.height, 0);

      sf2::vision::Detection2D det;
      det.bbox = box;
      det.has_corners = true;
      for (std::size_t k = 0; k < 4; ++k) {
        det.corners[k] = kps[k];
      }
      det.confidence = 0.88f;
      det.color_id = 0;  // blue
      det.num_id = 4;    // four
      detections.push_back(det);
    }

    bridge.set_gimbal_rotation(Eigen::Matrix3d::Identity());
    bridge.set_absolute_reference_context(1, static_cast<std::uint32_t>(f * 10000), false, true);
    const auto result = bridge.process_frame(frame, detections, t, 15.5, false);

    if (f >= 5) {
      checked++;
      if (!result.aim_valid) {
        blocked++;
      } else {
        if (last_cmd_id >= 0 && result.aim_command_armor_id != last_cmd_id) {
          switches++;
        }
        last_cmd_id = result.aim_command_armor_id;
      }
      EXPECT_TRUE(result.aim_valid) << "frame=" << f << " reason=" << result.aim_block_reason;
    }
  }

  std::cout << "[SIM] Mer131DualArmor45: checked=" << checked
            << ", blocked=" << blocked << ", switches=" << switches << "\n";
  EXPECT_EQ(blocked, 0);
  EXPECT_EQ(switches, 0);
}

}  // namespace
}  // namespace auto_aim
