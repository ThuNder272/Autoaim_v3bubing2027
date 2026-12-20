#include "target.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig, const OutpostConfig & outpost_config, double switch_hold_margin,
  int switch_confirm_frames, double process_noise_xy, double process_noise_yaw,
  double process_noise_z, TrackingFrame tracking_frame)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  outpost_config_(outpost_config),
  outpost_estimator_(outpost_config),
  armor_num_(armor_num),
  switch_count_(0),
  update_count_(0),
  pending_id_(-1),
  pending_switch_count_(0),
  switch_hold_margin_(std::max(0.0, switch_hold_margin)),
  switch_confirm_frames_(std::max(1, switch_confirm_frames)),
  process_noise_xy_(std::max(1e-3, process_noise_xy)),
  process_noise_yaw_(std::max(1e-3, process_noise_yaw)),
  process_noise_z_(std::max(1e-3, process_noise_z)),
  tracking_frame_(tracking_frame),
  is_switch_(false),
  is_converged_(false),
  t_(t)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::Vector3d & xyz = armor_xyz(armor);
  const Eigen::Vector3d & ypr = armor_ypr(armor);

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // x vx y vy z vz a w r l h
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  Eigen::VectorXd x0{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0}};  //初始化预测量
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
  aim_z_anchor_ = x0[4];
}

Target::Target(double x, double vyaw, double radius, double h)
: name(ArmorName::one),
  armor_type(ArmorType::small),
  outpost_config_{},
  outpost_estimator_(outpost_config_),
  armor_num_(4)
{
  outpost_config_.validate();
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

const Eigen::Vector3d & Target::armor_xyz(const Armor & armor) const
{
  return tracking_frame_ == TrackingFrame::aim_world ? armor.xyz_in_world : armor.xyz_in_gimbal;
}

const Eigen::Vector3d & Target::armor_ypd(const Armor & armor) const
{
  return tracking_frame_ == TrackingFrame::aim_world ? armor.ypd_in_world : armor.ypd_in_gimbal;
}

const Eigen::Vector3d & Target::armor_ypr(const Armor & armor) const
{
  return tracking_frame_ == TrackingFrame::aim_world ? armor.ypr_in_world : armor.ypr_in_gimbal;
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  predict(t, 0.0, Eigen::Matrix3d::Identity());
}

void Target::predict(
  std::chrono::steady_clock::time_point t, double gimbal_dpsi_rad,
  const Eigen::Matrix3d & gimbal_dR)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt, gimbal_dpsi_rad, gimbal_dR);
  t_ = t;
}

void Target::predict(double dt)
{
  predict(dt, 0.0, Eigen::Matrix3d::Identity());
}

void Target::predict(double dt, double gimbal_dpsi_rad, const Eigen::Matrix3d & gimbal_dR)
{
  // legacy gimbal 模式的云台自运动补偿:状态(x,y,z)/(vx,vy,vz)与协方差先从
  // 上一帧枪口系旋转到当前枪口系,装甲朝向平移 -Δψ。aim_world 模式保持
  // 世界系状态与协方差不动,只执行下面的 CV/CYR 过程模型。
  constexpr double kRotationEps = 1e-9;
  const bool has_gimbal_rotation =
    tracking_frame_ == TrackingFrame::gimbal &&
    (std::abs(gimbal_dpsi_rad) > kRotationEps ||
     (gimbal_dR - Eigen::Matrix3d::Identity()).norm() > kRotationEps);
  if (has_gimbal_rotation) {
    const Eigen::Vector3d p_prev{ekf_.x[0], ekf_.x[2], ekf_.x[4]};
    const Eigen::Vector3d v_prev{ekf_.x[1], ekf_.x[3], ekf_.x[5]};
    const Eigen::Vector3d p_now = gimbal_dR * p_prev;
    const Eigen::Vector3d v_now = gimbal_dR * v_prev;
    ekf_.x[0] = p_now[0];
    ekf_.x[2] = p_now[1];
    ekf_.x[4] = p_now[2];
    ekf_.x[1] = v_now[0];
    ekf_.x[3] = v_now[1];
    ekf_.x[5] = v_now[2];
    ekf_.x[6] = tools::limit_rad(ekf_.x[6] - gimbal_dpsi_rad);

    // J = ∂x_new/∂x_prev:位置块与速度块各自乘 gimbal_dR,其余状态不变。
    Eigen::MatrixXd J = Eigen::MatrixXd::Identity(ekf_.x.size(), ekf_.x.size());
    const int pos_idx[3] = {0, 2, 4};
    const int vel_idx[3] = {1, 3, 5};
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        J(pos_idx[r], pos_idx[c]) = gimbal_dR(r, c);
        J(vel_idx[r], vel_idx[c]) = gimbal_dR(r, c);
      }
    }
    ekf_.P = J * ekf_.P * J.transpose();
  }

  // 状态转移矩阵
  // clang-format off
  Eigen::MatrixXd F{
    {1, dt,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    {0,  1,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  1, dt,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  0,  1,  0,  0,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  1, dt,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,  1,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  1, dt,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  1,  0,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  1,  0,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  0,  1,  0},
    {0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  1}
  };
  // clang-format on

  // Piecewise White Noise Model
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  double v1, v2;
  double v1_z;
  if (name == ArmorName::outpost) {
    v1 = 10;   // 前哨站加速度方差
    v2 = 0.1;  // 前哨站角加速度方差
    v1_z = v1;
  } else if (jumped && std::abs(ekf_.x[7]) >= 1.5) {
    // 确认小陀螺后将平移噪声压至 <=0.3（对标 RMCS v2 noise_vx=0.2）、旋转噪声 <=12.0：
    // 在 R_yaw=1e-3 下，v1=4.0 仍会在 300ms 单板观测期把自转吸成 +0.35m/s 假平移速度 vy，
    // 造成预瞄等待点漂移 +2.19°、新板露头时猛烈反拉 -1.92° 把云台拽出滞后；
    // v1<=0.3 彻底消除假 vy 漂移，同时保持非旋转态 Q_xy=16/Q_yaw=30 快速起转与急刹响应。
    v1 = std::min(process_noise_xy_, 0.3);
    v2 = std::min(process_noise_yaw_, 4.0);
    v1_z = process_noise_z_;
  } else {
    v1 = process_noise_xy_;
    v2 = process_noise_yaw_;
    v1_z = process_noise_z_;
  }
  auto a = dt * dt * dt * dt / 4;
  auto b = dt * dt * dt / 2;
  auto c = dt * dt;
  // 预测过程噪声偏差的方差
  // clang-format off
  Eigen::MatrixXd Q{
    {a * v1, b * v1,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {b * v1, c * v1,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0, a * v1, b * v1,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0, b * v1, c * v1,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0, a * v1_z, b * v1_z,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0, b * v1_z, c * v1_z,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0, a * v2, b * v2, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0, b * v2, c * v2, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,      0,      0,      0,      0, 0, 0, 0}
  };
  // clang-format on

  // 防止夹角求和出现异常值
  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[6] = tools::limit_rad(x_prior[6]);
    return x_prior;
  };

  if (name == ArmorName::outpost && std::isfinite(dt) && dt > 0.0) {
    switch (outpost_estimator_.direction()) {
      case OutpostDirection::counter_clockwise:
        ekf_.x[7] = outpost_config_.fixed_omega_rad_s;
        break;
      case OutpostDirection::clockwise:
        ekf_.x[7] = -outpost_config_.fixed_omega_rad_s;
        break;
      case OutpostDirection::stable:
        ekf_.x[7] = 0.0;
        break;
      case OutpostDirection::unknown:
        break;
    }
  }

  ekf_.predict(F, Q, f);
}

void Target::update(const Armor & armor, std::optional<int> association_id)
{
  // z 一致性门(RPS26 生产实践,|z_obs|>1.2 丢弃的同族思想):高度是缓变量,
  // 成熟滤波器对 |obs_z - z| > 0.6m 的观测拒收——大偏差必是斜视角/运动
  // 模糊下 PnP 的多模态错误解,放行会把 z/vz 拉飞(23:00 台架:ekf_z ±0.9m
  // 每帧跳 0.3~0.5m,vz 撞满 ±0.5 钳幅翻转,pitch 参考 ±9° 摆动)
  if (update_count_ > 10 && std::abs(armor_xyz(armor)[2] - ekf_.x[4]) > 0.6) {
    return;
  }
  // 瞄准 z 锚:首帧初始化,之后每帧最多移动 1.5cm(τ≈7 帧/0.1m)。z 疯摆
  // ±0.5m 时锚点波动被压到 ±0.8cm(5m 处 pitch 0.09°);真高变化 0.5m
  // 约 0.35s 跟平
  if (update_count_ == 0) {
    aim_z_anchor_ = ekf_.x[4];
  } else {
    aim_z_anchor_ += std::clamp(ekf_.x[4] - aim_z_anchor_, -0.015, 0.015);
  }
  const auto match = preview_match(armor);
  // 马氏关联路径由 Tracker 传入指派槽位;缺省(score 路径)沿用打分槽位
  const auto best_id = association_id.has_value() ? *association_id : match.best_id;
  auto id = best_id;
  if (!association_id.has_value() && update_count_ > 0 && best_id != last_id && match.has_last_candidate) {
    if (match.last_id_score <= match.best_score + switch_hold_margin_) {
      if (pending_id_ == best_id) {
        pending_switch_count_++;
      } else {
        pending_id_ = best_id;
        pending_switch_count_ = 1;
      }

      if (pending_switch_count_ < switch_confirm_frames_) {
        id = last_id;
      }
    } else {
      pending_id_ = -1;
      pending_switch_count_ = 0;
    }
  } else {
    pending_id_ = -1;
    pending_switch_count_ = 0;
  }

  if (id == best_id) {
    pending_id_ = -1;
    pending_switch_count_ = 0;
  }

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  if (name == ArmorName::outpost) {
    outpost_estimator_.observe(armor_ypr(armor)[0]);
  }

  update_ypda(armor, id);
}

Target::MatchResult Target::preview_match(const Armor & armor) const
{
  MatchResult result;
  const auto & xyza_list = armor_xyza_list();
  if (xyza_list.empty()) {
    return result;
  }

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  xyza_i_list.reserve(xyza_list.size());
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      const Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      const Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  const int candidate_count = std::min<int>(3, xyza_i_list.size());
  const auto score_eps = 1e-6;
  result.best_score = std::numeric_limits<double>::infinity();
  result.best_distance_error = std::numeric_limits<double>::infinity();
  result.last_id_score = std::numeric_limits<double>::infinity();
  result.last_id_distance_error = std::numeric_limits<double>::infinity();

  for (int i = 0; i < candidate_count; i++) {
    const auto & xyza = xyza_i_list[i].first;
    const int id = xyza_i_list[i].second;
    const Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    const auto & armor_ypr_value = armor_ypr(armor);
    const auto & armor_ypd_value = armor_ypd(armor);
    const auto score = std::abs(tools::limit_rad(armor_ypr_value[0] - xyza[3])) +
                       std::abs(tools::limit_rad(armor_ypd_value[0] - ypd[0]));
    const auto distance_error = std::abs(armor_ypd_value[2] - ypd[2]);

    if (
      score + score_eps < result.best_score ||
      (std::abs(score - result.best_score) <= score_eps &&
       distance_error < result.best_distance_error))
    {
      result.best_id = id;
      result.best_score = score;
      result.best_distance_error = distance_error;
    }

    if (id == last_id) {
      result.has_last_candidate = true;
      result.last_id_score = score;
      result.last_id_distance_error = distance_error;
    }
  }

  return result;
}

Eigen::MatrixXd Target::observation_R(const Armor & armor) const
{
  const auto & xyz = armor_xyz(armor);
  const auto & ypr = armor_ypr(armor);
  const auto & ypd = armor_ypd(armor);
  auto center_yaw = std::atan2(xyz[1], xyz[0]);
  auto delta_angle = tools::limit_rad(ypr[0] - center_yaw);
  // 距离噪声随距离平方与偏角平方增长(RPS26 公式):4m 处 σ≈0.5m 起,
  // 旧 log 公式同条件 σ≈0.31m 过于信任 PnP,z/高度观测被单帧噪声拽走
  const double distance_variance =
    distance_noise_k_ * ypd[2] * ypd[2] * (delta_angle * delta_angle + 1.0);
  // 按检测质量自适应:重投影误差大(模糊帧)的观测整体降权。静止干净帧
  // 实测 ±0.01m,模糊帧方位噪声 p95 达 13°——固定小 R 会把垃圾当真理
  double quality = 1.0;
  if (armor.pnp_reprojection_error > 0.0 && pnp_noise_k_ > 0.0) {
    quality = 1.0 + (armor.pnp_reprojection_error / pnp_noise_k_) *
                        (armor.pnp_reprojection_error / pnp_noise_k_);
    quality = std::min(quality, 100.0);
  }
  // 方位/俯仰观测方差由 4e-3 (σ=3.62°) 收紧到 1e-3 (σ=1.81°)：干净帧实测噪声 <0.05°，
  // 过松的 R 会让平移急刹/变向收敛慢至 ~1.2s；模糊帧仍由 quality 因子自动降权。
  Eigen::VectorXd R_dig{
    {1e-3 * quality, 1e-3 * quality, distance_variance * quality,
     (log(std::abs(ypd[2]) + 1) / 200 + 9e-2) * quality}};
  return R_dig.asDiagonal();
}

Eigen::Vector4d Target::h_ypda(const Eigen::VectorXd & x, int id) const
{
  Eigen::VectorXd xyz = h_armor_xyz(x, id);
  Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  return {ypd[0], ypd[1], ypd[2], angle};
}

Eigen::VectorXd Target::subtract_ypda(const Eigen::VectorXd & a, const Eigen::VectorXd & b)
{
  // 防止夹角求差出现异常值
  Eigen::VectorXd c = a - b;
  c[0] = tools::limit_rad(c[0]);
  c[1] = tools::limit_rad(c[1]);
  c[3] = tools::limit_rad(c[3]);
  return c;
}

Target::MahalanobisMatchResult Target::preview_match_mahalanobis(
  const Armor & armor, double gate_chi2)
{
  MahalanobisMatchResult result;
  result.best_d2 = std::numeric_limits<double>::infinity();
  result.best_id = -1;

  const Eigen::Vector3d & ypd = armor_ypd(armor);
  const Eigen::Vector3d & ypr = armor_ypr(armor);
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};

  // 观测噪声与 update_ypda 完全一致,gate 与更新使用同一统计量
  const Eigen::MatrixXd R = observation_R(armor);

  // 对同 ID 的每个候选槽位(3/4 块)计算预测观测与 d²_i(清单 6.2),
  // 先验语义:x/P 为 predict 之后、update 之前的值。
  for (int id = 0; id < armor_num_; id++) {
    const Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
    const double d2 = ekf_.compute_mahalanobis(
      z, H, R,
      [this, id](const Eigen::VectorXd & x) { return h_ypda(x, id); },
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return subtract_ypda(a, b); });

    if (d2 < result.best_d2) {
      result.best_d2 = d2;
      result.best_id = id;
    }
  }

  // 卡方 gate(清单 6.3):只有最小 d² 低于 gate 才接受,超 gate 一律拒绝
  result.gate_passed = result.best_id >= 0 && result.best_d2 < gate_chi2;
  return result;
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  const Eigen::MatrixXd R = observation_R(armor);

  // 定义非线性转换函数h: x -> z
  auto h = [this, id](const Eigen::VectorXd & x) -> Eigen::Vector4d { return h_ypda(x, id); };

  const Eigen::Vector3d & ypd = armor_ypd(armor);
  const Eigen::Vector3d & ypr = armor_ypr(armor);
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
    return subtract_ypda(a, b);
  });

  // vz 物理钳幅 ±0.5m/s:目标垂直速度本身慢(上下坡/台阶级),PnP 高度噪声
  // 学出的 ±4.7m/s 假垂直速度经 0.3s 提前时域放大成 pitch 参考大幅摆动
  ekf_.x[5] = std::clamp(ekf_.x[5], -0.5, 0.5);
  // vx/vy 物理钳幅 ±4m/s(RM 场地极限):速度估计是提前量的放大器,
  // 观测噪声学出的假速度从根上限制(2026-10-28 静止目标乱飞:瞄准 12↔23°)
  ekf_.x[1] = std::clamp(ekf_.x[1], -4.0, 4.0);
  ekf_.x[3] = std::clamp(ekf_.x[3], -4.0, 4.0);
}

OutpostDirection Target::outpost_direction() const { return outpost_estimator_.direction(); }

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }

const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    // 瞄准消费面换锚定 z,保留板间高度差结构(h_armor_xyz 的 z-x[4] 偏移)
    xyz[2] = aim_z_anchor_ + (xyz[2] - ekf_.x[4]);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  const bool radius_ok = std::isfinite(ekf_.x[8]) && ekf_.x[8] > 0.05 && ekf_.x[8] < 0.5;
  if (name == ArmorName::outpost) {
    const bool heights_ok =
      std::isfinite(ekf_.x[9]) && std::isfinite(ekf_.x[10]) &&
      std::abs(ekf_.x[9]) <= outpost_config_.max_abs_height_offset_m &&
      std::abs(ekf_.x[10]) <= outpost_config_.max_abs_height_offset_m;
    return !(radius_ok && heights_ok);
  }

  auto r_ok = ekf_.x[8] > 0.05 && ekf_.x[8] < 0.5;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > 0.05 && ekf_.x[8] + ekf_.x[9] < 0.5;

  if (r_ok && l_ok) return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", ekf_.x[8], ekf_.x[9]);
  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  const bool normal_alt_plate = armor_num_ == 4 && (id == 1 || id == 3);
  const double radius = normal_alt_plate ? x[8] + x[9] : x[8];
  double z_offset = normal_alt_plate ? x[10] : 0.0;
  if (name == ArmorName::outpost) {
    z_offset = id == 1 ? x[9] : id == 2 ? x[10] : 0.0;
  }
  return {
    x[0] - radius * std::cos(angle),
    x[2] - radius * std::sin(angle),
    x[4] + z_offset};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  const bool normal_alt_plate = armor_num_ == 4 && (id == 1 || id == 3);

  auto r = (normal_alt_plate) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (normal_alt_plate) ? -std::cos(angle) : 0.0;
  auto dy_dl = (normal_alt_plate) ? -std::sin(angle) : 0.0;

  const double dz_dstate9 = name == ArmorName::outpost && id == 1 ? 1.0 : 0.0;
  const double dz_dstate10 =
    name == ArmorName::outpost ? (id == 2 ? 1.0 : 0.0) : (normal_alt_plate ? 1.0 : 0.0);

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,          0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,          0},
    {0, 0, 0, 0, 1, 0,     0, 0,     0, dz_dstate9, dz_dstate10},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,          0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit() { return isinit; }

}  // namespace auto_aim
