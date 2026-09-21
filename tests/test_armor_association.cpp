#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <list>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "tools/math_tools.hpp"
#include "tracker.hpp"

namespace auto_aim
{
namespace
{
using namespace std::chrono_literals;

constexpr float kImageWidth = 640.f;
constexpr float kImageHeight = 640.f;
constexpr int kThreeClassId = 9;  // blue, three, small(普通 4 板兵种)
// 清单 6.3:4 自由度 99% 卡方 gate 默认值
constexpr double kDefaultGateChi2 = 13.277;

std::string write_temp_yaml(const std::string & contents)
{
  static int counter = 0;
  const auto path = std::filesystem::temp_directory_path() /
                    ("sf2_armor_assoc_" +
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

// Flat YAML:Tracker 和 Solver 读顶层键(与 test_outpost_tracker_lock 一致)。
// extra_keys 追加本任务新增的 tracker_association_mode / tracker_assoc_gate_chi2。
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

// ---------------- 合成小陀螺目标(目标层,不经 Solver) ----------------

constexpr double kSpinCenterX = 2.0;
constexpr double kSpinCenterY = 0.0;
constexpr double kSpinCenterZ = 0.0;
constexpr double kSpinRadius = 0.2;
constexpr double kSpinVyaw = 8.0;  // rad/s
constexpr double kDt = 0.01;       // 100 Hz
constexpr double kTheta0 = 0.3;

Armor make_spin_armor(double yaw)
{
  const std::vector<cv::Point2f> kps{{0.f, 0.f}, {20.f, 0.f}, {20.f, 10.f}, {0.f, 10.f}};
  Armor armor(kThreeClassId, 1.0f, cv::Rect(0, 0, 20, 10), kps);
  armor.xyz_in_world = {
    kSpinCenterX - kSpinRadius * std::cos(yaw), kSpinCenterY - kSpinRadius * std::sin(yaw),
    kSpinCenterZ};
  armor.ypr_in_world = {yaw, 0.0, 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.xyz_in_gimbal = armor.xyz_in_world;
  armor.ypr_in_gimbal = armor.ypr_in_world;
  armor.ypd_in_gimbal = armor.ypd_in_world;
  return armor;
}

// 带观测噪声的合成帧:xyz 每轴 + N(0, sigma_pos),yaw + N(0, sigma_yaw),
// ypd 由噪声后的 xyz 重算(与 solver 的观测模型一致)。
Armor make_noisy_spin_armor(double yaw, double sigma_pos, double sigma_yaw, std::mt19937 & rng)
{
  Armor armor = make_spin_armor(yaw);
  std::normal_distribution<double> std_normal(0.0, 1.0);
  for (int k = 0; k < armor.xyz_in_world.size(); k++) {
    armor.xyz_in_world[k] += sigma_pos * std_normal(rng);
  }
  armor.ypr_in_world[0] += sigma_yaw * std_normal(rng);
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.xyz_in_gimbal = armor.xyz_in_world;
  armor.ypr_in_gimbal = armor.ypr_in_world;
  armor.ypd_in_gimbal = armor.ypd_in_world;
  return armor;
}

// 槽位 i 的朝向角 = theta + i * 2π / 4,与 Target::h_armor_xyz 的约定一致
double slot_yaw(double theta, int slot) { return theta + slot * CV_PI / 2.0; }

// 最朝向相机(+x 方向)的槽位:cos(yaw) 最大
int front_slot(double theta)
{
  int best = 0;
  double best_cos = -2.0;
  for (int i = 0; i < 4; i++) {
    const double c = std::cos(slot_yaw(theta, i));
    if (c > best_cos) {
      best_cos = c;
      best = i;
    }
  }
  return best;
}

Target make_spin_target(std::chrono::steady_clock::time_point t0, double theta0)
{
  const Armor init_armor = make_spin_armor(theta0);
  OutpostConfig outpost_config{};
  outpost_config.validate();
  Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
  return Target(init_armor, t0, kSpinRadius, 4, P0_dig, outpost_config);
}

// ---------------- Tracker 层(经 Solver 重投影 + PnP) ----------------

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

struct TrackerSpinParams
{
  double center_x = kSpinCenterX;
  double center_y = kSpinCenterY;
  double center_z = kSpinCenterZ;
  double radius = kSpinRadius;
  double vyaw = kSpinVyaw;
  double dt = kDt;
  double theta0 = kTheta0;
};

// Tracker 层合成帧:真值位姿加噪声后重投影,由 tracker 内部走 PnP。
// y_outlier / yaw_outlier 注入单帧坏 PnP 野值(确定项,不消耗随机数,
// 保证同一 seed 下各序列的噪声流完全一致)。横向位置大幅偏移是坏 PnP
// 的典型表现,且落在观测量 bearing 的强约束通道上。
Armor tracker_frame_armor(
  const Solver & solver, const TrackerSpinParams & p, double theta, double sigma_pos,
  double sigma_yaw, std::mt19937 & rng, double y_outlier = 0.0, double yaw_outlier = 0.0)
{
  const int slot = front_slot(theta);
  const double true_yaw = slot_yaw(theta, slot);
  std::normal_distribution<double> std_normal(0.0, 1.0);
  Eigen::Vector3d xyz{
    p.center_x - p.radius * std::cos(true_yaw), p.center_y - p.radius * std::sin(true_yaw),
    p.center_z};
  for (int k = 0; k < xyz.size(); k++) {
    xyz[k] += sigma_pos * std_normal(rng);
  }
  xyz[1] += y_outlier;
  return make_reprojected_armor(solver, xyz, true_yaw + yaw_outlier);
}

enum class ProbeFrameAction
{
  kOutlier,  // 单帧坏 PnP 野值(横向位置 y + 0.7m)
  kEmpty     // 空帧:纯预测对照(无观测,不更新)
};

struct SequenceOutcome
{
  bool has_x_at_probe = false;
  Eigen::VectorXd ekf_x_at_probe;
  std::string state_at_probe;
  Tracker::DebugSelectionInfo info_at_probe;
  std::string state_after_recovery;
};

// 30 帧正常 → 第 31 帧按 probe_action 注入 → 第 32 帧正常恢复。
SequenceOutcome run_spin_sequence(
  Solver & solver, Tracker & tracker, unsigned seed, ProbeFrameAction probe_action)
{
  const TrackerSpinParams p;
  std::mt19937 rng(seed);
  const auto t0 = std::chrono::steady_clock::now();

  SequenceOutcome out;
  for (int k = 1; k <= 32; k++) {
    const auto t = t0 + std::chrono::milliseconds(10 * k);
    const double theta = p.theta0 + p.vyaw * p.dt * k;

    // 第 31 帧按 probe_action 注入;kOutlier 的野值不含随机噪声项
    const bool at_probe = (k == 31);
    std::list<Armor> armors;
    if (probe_action == ProbeFrameAction::kOutlier && at_probe) {
      armors.push_back(
        tracker_frame_armor(solver, p, theta, 0.0, 0.0, rng, 0.7, 0.0));  // 坏 PnP 野值
    } else if (!(probe_action == ProbeFrameAction::kEmpty && at_probe)) {
      armors.push_back(tracker_frame_armor(solver, p, theta, 0.02, 0.1, rng));
    }
    // kEmpty at probe:armors 保持为空,纯预测对照(候选为空,不更新)

    auto targets = tracker.track(armors, t);
    if (at_probe) {
      out.state_at_probe = tracker.state();
      out.info_at_probe = tracker.last_selection_info();
      if (!targets.empty()) {
        out.ekf_x_at_probe = targets.front().ekf_x();
        out.has_x_at_probe = true;
      }
    }
    if (k == 32) {
      out.state_after_recovery = tracker.state();
    }
  }
  return out;
}

SequenceOutcome run_spin_sequence(
  const std::string & yaml_contents, unsigned seed, ProbeFrameAction probe_action)
{
  const auto yaml_path = write_temp_yaml(yaml_contents);
  TempYaml guard{yaml_path};
  Solver solver(yaml_path);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  Tracker tracker(yaml_path, solver);
  return run_spin_sequence(solver, tracker, seed, probe_action);
}

// ---------------- EKF compute_mahalanobis ----------------

// 线性系统:d² = νᵀ S⁻¹ ν,S = H·P·Hᵀ + R,且不得修改滤波器状态。
TEST(EkfMahalanobis, LinearCaseMatchesBruteForceAndLeavesFilterUntouched)
{
  Eigen::VectorXd x0(2);
  x0 << 1.0, -2.0;
  Eigen::MatrixXd P0(2, 2);
  P0 << 1.0, 0.5, 0.5, 2.0;
  tools::ExtendedKalmanFilter ekf(x0, P0);

  const Eigen::MatrixXd H = Eigen::Matrix2d::Identity();
  Eigen::MatrixXd R(2, 2);
  R << 0.1, 0.0, 0.0, 4.0;
  Eigen::VectorXd z(2);
  z << 2.0, 4.0;  // ν = z - x = [1, 6]

  const Eigen::VectorXd nu = z - x0;
  const Eigen::MatrixXd S = P0 + R;
  const double expected = (nu.transpose() * S.inverse() * nu)(0, 0);

  const double d2 = ekf.compute_mahalanobis(z, H, R);
  EXPECT_NEAR(d2, expected, 1e-9);

  // innovation / S 查询(清单 6.2:避免关联层重复计算)
  ASSERT_EQ(ekf.last_mahalanobis_innovation().size(), 2);
  EXPECT_NEAR(ekf.last_mahalanobis_innovation()[0], 1.0, 1e-12);
  EXPECT_NEAR(ekf.last_mahalanobis_innovation()[1], 6.0, 1e-12);
  EXPECT_TRUE(ekf.last_mahalanobis_S().isApprox(S, 1e-12));

  // 只读评估:滤波器状态与协方差不得被修改
  EXPECT_TRUE(ekf.x.isApprox(x0, 1e-15));
  EXPECT_TRUE(ekf.P.isApprox(P0, 1e-15));
}

// 非线性 h + 角度绕差 z_subtract 重载:跨 ±π 的角度差必须按绕差计算。
TEST(EkfMahalanobis, NonlinearOverloadAppliesWrappedSubtraction)
{
  Eigen::VectorXd x0(2);
  x0 << 1.0, 3.1;
  Eigen::MatrixXd P0 = Eigen::Matrix2d::Identity();
  tools::ExtendedKalmanFilter ekf(x0, P0);

  const Eigen::MatrixXd H = Eigen::Matrix2d::Identity();
  const Eigen::MatrixXd R = Eigen::Matrix2d::Identity();
  Eigen::VectorXd z(2);
  z << 1.0, -3.1;  // 角度分量:-3.1 vs 预测 3.1,原始差 -6.2,绕差 ≈ 0.0832

  auto wrap_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
    Eigen::VectorXd c = a - b;
    for (int i = 0; i < c.size(); i++) {
      c[i] = std::atan2(std::sin(c[i]), std::cos(c[i]));
    }
    return c;
  };
  auto h = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd r(2);
    r << x[0], x[1];
    return r;
  };

  const double d2_wrapped = ekf.compute_mahalanobis(z, H, R, h, wrap_subtract);
  // 绕差 = -6.2 + 2π ≈ 0.0831853;S = P + R = 2I,d² = 绕差²/2
  const double wrap_diff = std::atan2(std::sin(-6.2), std::cos(-6.2));
  EXPECT_NEAR(d2_wrapped, wrap_diff * wrap_diff / 2.0, 1e-9);

  // 线性重载(无绕差)对同一观测给出原始差对应的 d²
  const double d2_raw = ekf.compute_mahalanobis(z, H, R);
  EXPECT_NEAR(d2_raw, 6.2 * 6.2 / 2.0, 1e-9);
}

// ---------------- Target 层马氏关联 ----------------

// 清单 6.3:合成小陀螺目标,噪声下槽位指派正确率 ≥ 95%。
TEST(ArmorAssociationMahalanobis, SpinningTargetSlotAssignmentAccuracyAtLeast95Percent)
{
  std::mt19937 rng(20260830u);
  const double sigma_pos = 0.04;  // m,PnP 位置噪声
  const double sigma_yaw = 0.15;  // rad,PnP 朝向噪声

  const auto t0 = std::chrono::steady_clock::now();
  Target target = make_spin_target(t0, kTheta0);

  const int warmup_frames = 30;  // 等待 vyaw 收敛
  const int total_frames = 330;
  int evaluated = 0;
  int gate_passed = 0;
  int assigned = 0;

  for (int k = 1; k <= total_frames; k++) {
    const auto t = t0 + std::chrono::milliseconds(10 * k);
    const double theta = kTheta0 + kSpinVyaw * kDt * k;
    target.predict(t);

    const int slot = front_slot(theta);
    const Armor obs =
      make_noisy_spin_armor(slot_yaw(theta, slot), sigma_pos, sigma_yaw, rng);

    const auto m = target.preview_match_mahalanobis(obs, kDefaultGateChi2);
    if (k > warmup_frames) {
      evaluated++;
      if (m.gate_passed) gate_passed++;
      if (m.gate_passed && m.best_id == slot) assigned++;
    }

    // 与 Tracker 马氏路径一致:通过 gate 才更新
    if (m.gate_passed) {
      target.update(obs, m.best_id);
    }
  }

  EXPECT_EQ(evaluated, 300);
  const double accuracy = static_cast<double>(assigned) / evaluated;
  const double pass_rate = static_cast<double>(gate_passed) / evaluated;
  EXPECT_GE(accuracy, 0.95) << "slot assignment accuracy = " << accuracy;
  EXPECT_GE(pass_rate, 0.95) << "gate pass rate = " << pass_rate;
}

// 清单 6.3:单帧坏 PnP 野值的 d² 必须超过默认 gate,正常帧仍通过。
TEST(ArmorAssociationMahalanobis, BadPnpOutlierExceedsDefaultGateWhileGoodFramePasses)
{
  std::mt19937 rng(20260831u);
  const auto t0 = std::chrono::steady_clock::now();
  Target target = make_spin_target(t0, kTheta0);

  for (int k = 1; k <= 40; k++) {
    const auto t = t0 + std::chrono::milliseconds(10 * k);
    const double theta = kTheta0 + kSpinVyaw * kDt * k;
    target.predict(t);
    const int slot = front_slot(theta);
    const Armor obs = make_noisy_spin_armor(slot_yaw(theta, slot), 0.02, 0.1, rng);
    const auto m = target.preview_match_mahalanobis(obs, kDefaultGateChi2);
    ASSERT_TRUE(m.gate_passed) << "good frame " << k << " rejected, d2=" << m.best_d2;
    target.update(obs, m.best_id);
  }

  // 野值:位置 y 偏 0.6m + 朝向偏 1.2rad(坏 PnP 典型表现)
  const double theta = kTheta0 + kSpinVyaw * kDt * 41;
  const int slot = front_slot(theta);
  Armor outlier = make_spin_armor(slot_yaw(theta, slot) + 1.2);
  outlier.xyz_in_world[1] += 0.6;
  outlier.ypd_in_world = tools::xyz2ypd(outlier.xyz_in_world);
  outlier.xyz_in_gimbal = outlier.xyz_in_world;
  outlier.ypr_in_gimbal = outlier.ypr_in_world;
  outlier.ypd_in_gimbal = outlier.ypd_in_world;

  const auto m_outlier = target.preview_match_mahalanobis(outlier, kDefaultGateChi2);
  EXPECT_FALSE(m_outlier.gate_passed);
  EXPECT_GE(m_outlier.best_d2, kDefaultGateChi2);

  // 紧接着的正常帧仍然通过 gate
  const auto t = t0 + std::chrono::milliseconds(10 * 42);
  target.predict(t);
  const Armor good = make_noisy_spin_armor(slot_yaw(theta, slot) + kSpinVyaw * kDt, 0.02, 0.1, rng);
  const auto m_good = target.preview_match_mahalanobis(good, kDefaultGateChi2);
  EXPECT_TRUE(m_good.gate_passed);
  EXPECT_EQ(m_good.best_id, slot);
}

// ---------------- Tracker 层:gate 拒绝走 temp_lost,状态不被带偏 ----------------

// 清单 6.3:mahalanobis 模式下,超 gate 的单帧野值被拒绝 → 关联失败走既有
// temp_lost 计数;EKF 只做了 predict,状态必须与"纯预测对照帧"完全一致。
TEST(ArmorAssociationTracker, MahalanobisModeRejectsOutlierAndKeepsEkfStateUntouched)
{
  const unsigned seed = 42u;
  const auto outlier_run =
    run_spin_sequence(tracker_yaml("tracker_association_mode: mahalanobis\n"), seed,
                      ProbeFrameAction::kOutlier);
  const auto control_run =
    run_spin_sequence(tracker_yaml("tracker_association_mode: mahalanobis\n"), seed,
                      ProbeFrameAction::kEmpty);

  // 关联失败:所有候选超 gate → 走 temp_lost 计数,且没有观测被消费
  EXPECT_EQ(outlier_run.state_at_probe, "temp_lost");
  EXPECT_FALSE(outlier_run.info_at_probe.assoc_gate_pass);
  EXPECT_GT(outlier_run.info_at_probe.assoc_d2, kDefaultGateChi2);
  EXPECT_FALSE(outlier_run.info_at_probe.selected_observation_available);

  // EKF 状态不被带偏:与纯预测对照一致
  ASSERT_TRUE(outlier_run.has_x_at_probe);
  ASSERT_TRUE(control_run.has_x_at_probe);
  EXPECT_LT((outlier_run.ekf_x_at_probe - control_run.ekf_x_at_probe).norm(), 1e-12);

  // 下一正常帧恢复
  EXPECT_EQ(outlier_run.state_after_recovery, "tracking");
}

// 默认配置(无新键)= score 模式:同一野值被照常消费(无 gate 保护),
// assoc 调试字段保持默认 —— 保持升级前行为。
// (score 模式消费野值后是否触发既有 diverged 保护属于升级前已有行为,不作断言。)
TEST(ArmorAssociationTracker, DefaultModeIsScoreAndConsumesOutlierWithoutGate)
{
  const unsigned seed = 42u;
  const auto outlier_run =
    run_spin_sequence(tracker_yaml(), seed, ProbeFrameAction::kOutlier);
  const auto control_run =
    run_spin_sequence(tracker_yaml(), seed, ProbeFrameAction::kEmpty);

  // score 模式:野值被照常选中并消费(与 mahalanobis 模式的拒绝形成对照)
  EXPECT_TRUE(outlier_run.info_at_probe.selected_observation_available);
  EXPECT_DOUBLE_EQ(outlier_run.info_at_probe.assoc_d2, 0.0);
  EXPECT_FALSE(outlier_run.info_at_probe.assoc_gate_pass);

  // 对照组:同一序列无 gate 拒绝路径,正常锁定
  EXPECT_EQ(control_run.state_after_recovery, "tracking");
}

// 配置链路:tracker_assoc_gate_chi2 键生效 —— 放宽 gate 后同一野值被接受,
// 且其 d² 确实超过默认 gate(证明默认拒绝来自 gate 而非偶然)。
// (接受野值后是否触发既有 diverged 保护属于升级前已有行为,不作断言。)
TEST(ArmorAssociationTracker, GateChi2KeyIsHonoredFromConfig)
{
  const unsigned seed = 42u;
  const auto relaxed_run = run_spin_sequence(
    tracker_yaml("tracker_association_mode: mahalanobis\ntracker_assoc_gate_chi2: 1000000.0\n"),
    seed, ProbeFrameAction::kOutlier);

  EXPECT_TRUE(relaxed_run.info_at_probe.assoc_gate_pass);
  EXPECT_GT(relaxed_run.info_at_probe.assoc_d2, kDefaultGateChi2);
  EXPECT_LT(relaxed_run.info_at_probe.assoc_d2, 1000000.0);
}

TEST(ArmorAssociationTracker, KeepsTrackingWhenOverlappingObservationClassFlickers)
{
  const auto yaml_path = write_temp_yaml(tracker_yaml());
  TempYaml guard{yaml_path};
  Solver solver(yaml_path);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  Tracker tracker(yaml_path, solver);
  const auto t0 = std::chrono::steady_clock::now();

  const Eigen::Vector3d xyz{2.0, 0.0, 0.0};
  auto stable = make_reprojected_armor(solver, xyz, 0.0);
  std::list<Armor> first{stable};
  tracker.track(first, t0 + 10ms);
  std::list<Armor> second{stable};
  tracker.track(second, t0 + 20ms);
  ASSERT_EQ(tracker.state(), "tracking");

  auto flickered = stable;
  flickered.name = ArmorName::sentry;
  flickered.type = ArmorType::big;
  std::list<Armor> third{flickered};
  tracker.track(third, t0 + 30ms);

  EXPECT_EQ(tracker.state(), "tracking");
  EXPECT_TRUE(tracker.last_selection_info().selected_observation_available);
}

TEST(ArmorAssociationTracker, KeepsTrackingWhenMovingObservationClassFlickers)
{
  const auto yaml_path = write_temp_yaml(tracker_yaml());
  TempYaml guard{yaml_path};
  Solver solver(yaml_path);
  solver.set_R_gimbal2world(Eigen::Matrix3d::Identity());
  Tracker tracker(yaml_path, solver);
  const auto t0 = std::chrono::steady_clock::now();

  auto stable = make_reprojected_armor(solver, Eigen::Vector3d{4.2, 0.0, 0.0}, 0.0);
  std::list<Armor> first{stable};
  tracker.track(first, t0 + 10ms);
  std::list<Armor> second{stable};
  tracker.track(second, t0 + 20ms);
  ASSERT_EQ(tracker.state(), "tracking");

  // About 20 px of inter-frame motion matches the failing robot trace. It is
  // the same physical plate, but strict IoU falls below the old 0.45 gate.
  auto moving = make_reprojected_armor(solver, Eigen::Vector3d{4.2, 0.06, 0.0}, 0.0);
  const double intersection = static_cast<double>((stable.box & moving.box).area());
  const double union_area =
    static_cast<double>(stable.box.area() + moving.box.area()) - intersection;
  ASSERT_GT(union_area, 0.0);
  ASSERT_LT(intersection / union_area, 0.45);
  moving.name = ArmorName::sentry;
  moving.type = ArmorType::big;
  std::list<Armor> third{moving};
  tracker.track(third, t0 + 30ms);

  EXPECT_EQ(tracker.state(), "tracking");
  EXPECT_TRUE(tracker.last_selection_info().selected_observation_available);
}

}  // namespace
}  // namespace auto_aim
