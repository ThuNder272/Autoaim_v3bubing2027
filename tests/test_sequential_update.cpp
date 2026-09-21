#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <list>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tools/math_tools.hpp"
#include "tracker.hpp"

namespace auto_aim
{
namespace
{
// 清单 6.4/6.6:同帧同 ID 多板序贯更新。
// 合成慢旋目标(vyaw=0.8 rad/s),第 31 帧按各用例注入 1~2 块同 ID 装甲板:
//   - 双板(槽 0 + 槽 1):两板均被序贯消费;
//   - 同槽位重复板(带小偏移,d² 略大但在 gate 内):只消费 d² 最小的一块;
//   - score 模式(默认配置):每帧仍只 update 一次,结果与"多出的板不存在"完全一致。
// 全程无观测噪声,保证各 run 进入第 31 帧的先验严格一致,
// 使"胜者=干净板"的断言可以用逐位一致的 EKF 状态来表达。

constexpr float kImageWidth = 640.f;
constexpr float kImageHeight = 640.f;
constexpr int kThreeClassId = 9;  // blue, three, small(普通 4 板兵种)

constexpr double kSpinCenterX = 2.0;
constexpr double kSpinCenterY = 0.0;
constexpr double kSpinCenterZ = 0.0;
constexpr double kSpinRadius = 0.2;
constexpr double kVyaw = 0.8;  // rad/s,慢旋:整个序列内槽 0 始终可见
constexpr double kDt = 0.01;   // 100 Hz
// 第 31 帧(探针帧)时 theta = -45°:槽 0 在 -45°、槽 1 在 +45°,
// 两块板都离轴向像面中心不远,PnP/关联都远离退化区。
constexpr double kThetaAtProbe = -CV_PI / 4.0;
constexpr double kTheta0 = kThetaAtProbe - kVyaw * kDt * 31.0;

std::string write_temp_yaml(const std::string & contents)
{
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_seq_update_" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                     "_" + std::to_string(counter++) + ".yaml");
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

struct TempYaml
{
  std::string path;
  ~TempYaml() { remove_if_exists(path); }
};

// Flat YAML:Tracker 和 Solver 读顶层键(与 test_armor_association 一致)。
std::string tracker_yaml(const std::string & extra_keys = "")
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
    "t_camera2gimbal: [0.0, 0.0, 0.0]\n" +
    extra_keys;
}

// ---------------- 合成帧(经 Solver 重投影 + PnP,与真实链路一致) ----------------

Armor make_reprojected_armor(const Solver & solver, const Eigen::Vector3d & xyz, double yaw)
{
  Armor probe(kThreeClassId, 1.0f, cv::Rect(), std::vector<cv::Point2f>(4, cv::Point2f(0.f, 0.f)));
  const auto points = solver.reproject_armor(xyz, yaw, probe.type, probe.name);
  const cv::Rect box = cv::boundingRect(points);
  Armor armor(kThreeClassId, 1.0f, box, points);
  armor.priority = ArmorPriority::first;
  armor.center_norm = cv::Point2f(armor.center.x / kImageWidth, armor.center.y / kImageHeight);
  return armor;
}

// 槽位 slot 的真值装甲板:中心 = 旋转中心 - r·(cos yaw, sin yaw),yaw = theta + slot·π/2
Armor make_slot_armor(const Solver & solver, double theta, int slot)
{
  const double yaw = theta + slot * CV_PI / 2.0;
  const Eigen::Vector3d xyz{
    kSpinCenterX - kSpinRadius * std::cos(yaw), kSpinCenterY - kSpinRadius * std::sin(yaw),
    kSpinCenterZ};
  return make_reprojected_armor(solver, xyz, yaw);
}

// 同一块板但 PnP 位姿带确定性偏差:中心沿世界 y 偏 dy,朝向偏 dyaw。
// 偏差远小于观测噪声 R(gate 内),用于构造"同槽位 d² 略大"的冲突候选。
Armor make_shifted_slot_armor(
  const Solver & solver, double theta, int slot, double dy, double dyaw)
{
  const double true_yaw = theta + slot * CV_PI / 2.0;
  const Eigen::Vector3d xyz{
    kSpinCenterX - kSpinRadius * std::cos(true_yaw),
    kSpinCenterY - kSpinRadius * std::sin(true_yaw) + dy, kSpinCenterZ};
  return make_reprojected_armor(solver, xyz, true_yaw + dyaw);
}

// ---------------- 序列执行:30 帧单板(槽 0)→ 第 31 帧探针 → 第 32 帧恢复 ----------------

struct SequenceOutcome
{
  bool has_x_at_probe = false;
  Eigen::VectorXd ekf_x_at_probe;
  double p_trace_at_probe = 0.0;
  std::string state_at_probe;
  std::string state_after_recovery;
  Tracker::DebugSelectionInfo info_at_probe;
};

using ProbeArmorFactory = std::function<std::vector<Armor>(double theta, const Solver &)>;

SequenceOutcome run_sequence(
  Solver & solver, Tracker & tracker, const ProbeArmorFactory & probe_armors)
{
  const auto t0 = std::chrono::steady_clock::now();
  SequenceOutcome out;
  for (int k = 1; k <= 32; k++) {
    const auto t = t0 + std::chrono::milliseconds(10 * k);
    const double theta = kTheta0 + kVyaw * kDt * k;

    std::list<Armor> armors;
    if (k == 31) {
      for (const auto & armor : probe_armors(theta, solver)) {
        armors.push_back(armor);
      }
    } else {
      armors.push_back(make_slot_armor(solver, theta, 0));
    }

    auto targets = tracker.track(armors, t);
    if (k == 31) {
      out.state_at_probe = tracker.state();
      out.info_at_probe = tracker.last_selection_info();
      if (!targets.empty()) {
        out.ekf_x_at_probe = targets.front().ekf_x();
        out.p_trace_at_probe = targets.front().ekf().P.trace();
        out.has_x_at_probe = true;
      }
    }
    if (k == 32) {
      out.state_after_recovery = tracker.state();
    }
  }
  return out;
}

SequenceOutcome run_sequence(
  const std::string & yaml_contents, const ProbeArmorFactory & probe_armors)
{
  const auto yaml_path = write_temp_yaml(yaml_contents);
  TempYaml guard{yaml_path};
  Solver solver(yaml_path);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  Tracker tracker(yaml_path, solver);
  return run_sequence(solver, tracker, probe_armors);
}

// 探针帧候选集
std::vector<Armor> single_slot_armors(double theta, const Solver & solver)
{
  return {make_slot_armor(solver, theta, 0)};
}

std::vector<Armor> dual_slot_armors(double theta, const Solver & solver)
{
  return {make_slot_armor(solver, theta, 0), make_slot_armor(solver, theta, 1)};
}

// 同槽位冲突:带偏移的重复板 + 干净板。重复板中心向像面中心偏 0.08 m
// (投影更靠近图像中心 → 排序后位于候选队列前部),朝向偏 0.2 rad;
// 两者都过 gate,必须由"d² 最小者胜出"选中干净板。
std::vector<Armor> conflicting_slot_armors(double theta, const Solver & solver)
{
  return {
    make_shifted_slot_armor(solver, theta, 0, -0.08, 0.2),
    make_slot_armor(solver, theta, 0)};
}

// gate 拒绝:坏 PnP 野值(中心偏 0.7 m,d² 超默认 gate)+ 干净板
std::vector<Armor> outlier_and_clean_armors(double theta, const Solver & solver)
{
  return {
    make_shifted_slot_armor(solver, theta, 0, 0.7, 0.0),
    make_slot_armor(solver, theta, 0)};
}

// ---------------- 双板同帧:两板均被序贯消费 ----------------

TEST(SequentialUpdateTracker, DualArmorsBothConsumedSequentially)
{
  const std::string yaml = tracker_yaml("tracker_association_mode: mahalanobis\n");

  const auto dual = run_sequence(yaml, dual_slot_armors);
  const auto single = run_sequence(yaml, single_slot_armors);

  ASSERT_TRUE(dual.has_x_at_probe);
  ASSERT_TRUE(single.has_x_at_probe);

  // 两块板(不同槽位)都被消费:n_updated = 2,无被拒板
  EXPECT_EQ(dual.info_at_probe.n_updated_armors, 2);
  EXPECT_EQ(dual.info_at_probe.n_rejected_armors, 0);
  EXPECT_TRUE(dual.info_at_probe.assoc_gate_pass);
  EXPECT_EQ(dual.state_at_probe, "tracking");
  EXPECT_EQ(dual.state_after_recovery, "tracking");

  // 对照:单板帧仍是一次消费
  EXPECT_EQ(single.info_at_probe.n_updated_armors, 1);
  EXPECT_EQ(single.info_at_probe.n_rejected_armors, 0);

  // 两板均被消费 → 信息量更大,后验协方差严格更小
  EXPECT_LT(dual.p_trace_at_probe, single.p_trace_at_probe);
}

// ---------------- 同槽位冲突:只消费 d² 最小的一块 ----------------

TEST(SequentialUpdateTracker, SameSlotConflictKeepsSmallestD2)
{
  const std::string yaml = tracker_yaml("tracker_association_mode: mahalanobis\n");

  const auto conflict = run_sequence(yaml, conflicting_slot_armors);
  const auto single = run_sequence(yaml, single_slot_armors);

  ASSERT_TRUE(conflict.has_x_at_probe);
  ASSERT_TRUE(single.has_x_at_probe);

  // 重复板在 gate 内但 d² 更大:被同槽位仲裁拒绝,只消费干净板
  EXPECT_EQ(conflict.info_at_probe.n_updated_armors, 1);
  EXPECT_EQ(conflict.info_at_probe.n_rejected_armors, 1);
  EXPECT_TRUE(conflict.info_at_probe.assoc_gate_pass);

  // 胜者是干净板:EKF 状态与"重复板不存在"的对照 run 逐位一致。
  // (若实现是"先到先得",排序在前的偏移板会被消费,状态必然偏离对照。)
  EXPECT_LT((conflict.ekf_x_at_probe - single.ekf_x_at_probe).norm(), 1e-9);
  EXPECT_EQ(conflict.state_after_recovery, "tracking");
}

// ---------------- gate 拒绝的板计入被拒数 ----------------

TEST(SequentialUpdateTracker, GateRejectedArmorCountedInRejections)
{
  const std::string yaml = tracker_yaml("tracker_association_mode: mahalanobis\n");

  const auto mixed = run_sequence(yaml, outlier_and_clean_armors);
  const auto single = run_sequence(yaml, single_slot_armors);

  ASSERT_TRUE(mixed.has_x_at_probe);
  ASSERT_TRUE(single.has_x_at_probe);

  // 野值超 gate 被拒,干净板正常消费
  EXPECT_EQ(mixed.info_at_probe.n_updated_armors, 1);
  EXPECT_EQ(mixed.info_at_probe.n_rejected_armors, 1);
  EXPECT_TRUE(mixed.info_at_probe.assoc_gate_pass);

  // 野值未影响滤波器状态
  EXPECT_LT((mixed.ekf_x_at_probe - single.ekf_x_at_probe).norm(), 1e-9);
}

// ---------------- score 模式回归:每帧仍只 update 一次,行为与升级前一致 ----------------

TEST(SequentialUpdateTracker, ScoreModeKeepsSingleUpdateBehavior)
{
  // 默认配置(无 tracker_association_mode 键)= score 模式
  const std::string yaml = tracker_yaml();

  const auto conflict = run_sequence(yaml, conflicting_slot_armors);
  const auto single = run_sequence(yaml, single_slot_armors);

  ASSERT_TRUE(conflict.has_x_at_probe);
  ASSERT_TRUE(single.has_x_at_probe);

  // score 模式每帧只选中一块板、update 一次
  EXPECT_EQ(conflict.info_at_probe.n_updated_armors, 1);
  EXPECT_EQ(conflict.info_at_probe.n_rejected_armors, 1);
  EXPECT_EQ(conflict.state_at_probe, "tracking");
  EXPECT_EQ(conflict.state_after_recovery, "tracking");

  // 与升级前一致:多出的同 ID 候选不影响选中板与 EKF 状态
  EXPECT_LT((conflict.ekf_x_at_probe - single.ekf_x_at_probe).norm(), 1e-9);
}

}  // namespace
}  // namespace auto_aim
