#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "tracking/bridge_config.hpp"

namespace auto_aim
{

using TrackingFrame = sf2::tracking::config::TrackingFrame;

class Target
{
public:
  struct MatchResult
  {
    int best_id = 0;
    double best_score = 1e10;
    double best_distance_error = 1e10;
    double last_id_score = 1e10;
    double last_id_distance_error = 1e10;
    bool has_last_candidate = false;
  };

  // 马氏关联结果(清单 6.2/6.3):取各候选槽位 d² 的最小值,
  // 仅当 d² < gate 才认为关联有效。
  struct MahalanobisMatchResult
  {
    bool gate_passed = false;
    int best_id = -1;
    double best_d2 = 1e10;
  };

  ArmorName name;
  ArmorType armor_type;
  ArmorPriority priority;
  bool jumped;
  int last_id;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, const OutpostConfig & outpost_config,
    double switch_hold_margin = 0.18, int switch_confirm_frames = 2,
    double process_noise_xy = 4.0, double process_noise_yaw = 8.0, double process_noise_z = 0.4,
    TrackingFrame tracking_frame = TrackingFrame::gimbal);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  // legacy gimbal 模式:predict 前先把状态从上一帧枪口系搬到当前枪口系;
  // aim_world 模式忽略云台自运动,状态与协方差始终留在世界系。
  // gimbal_dR = R_gimbal2world(当前帧)^-1 * R_gimbal2world(上一帧),
  // gimbal_dpsi_rad 为同一旋转的偏航分量(编码器 yaw 差,wrap 到 ±π)。
  void predict(
    std::chrono::steady_clock::time_point t, double gimbal_dpsi_rad,
    const Eigen::Matrix3d & gimbal_dR);
  void predict(double dt);
  void predict(double dt, double gimbal_dpsi_rad, const Eigen::Matrix3d & gimbal_dR);
  MatchResult preview_match(const Armor & armor) const;
  // 马氏关联路径(清单 6.2/6.3):对每个候选槽位(3/4 块)计算预测观测与 d²_i,
  // 取最小值;gate_passed = (min d² < gate_chi2)。注意会调用 EKF 的
  // compute_mahalanobis(只读评估,不改变滤波器状态),因此不为 const。
  MahalanobisMatchResult preview_match_mahalanobis(const Armor & armor, double gate_chi2);
  // association_id:由马氏关联指派的槽位;缺省时用 preview_match 的打分槽位
  // (既有 score 路径不变)。
  void update(const Armor & armor, std::optional<int> association_id = std::nullopt);

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;
  OutpostDirection outpost_direction() const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  OutpostConfig outpost_config_;
  OutpostDirectionEstimator outpost_estimator_;
  int armor_num_;
  int switch_count_;
  int update_count_;
  int pending_id_;
  int pending_switch_count_;
  double switch_hold_margin_ = 0.18;
  int switch_confirm_frames_ = 2;
  // EKF 过程噪声(越大越信量测);由 Tracker 配置传入,缺省为历史硬编码值
  double process_noise_xy_ = 4.0;
  double process_noise_yaw_ = 8.0;
  double process_noise_z_ = 0.4;
  TrackingFrame tracking_frame_ = TrackingFrame::gimbal;

  bool is_switch_, is_converged_;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  const Eigen::Vector3d & armor_xyz(const Armor & armor) const;
  const Eigen::Vector3d & armor_ypd(const Armor & armor) const;
  const Eigen::Vector3d & armor_ypr(const Armor & armor) const;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  // ypda 观测模型的共享组件:预计算 R(与 update_ypda/马氏关联一致)、
  // 预测观测 h(x, id) 与带角度绕差的 innovation
  Eigen::MatrixXd observation_R(const Armor & armor) const;
  Eigen::Vector4d h_ypda(const Eigen::VectorXd & x, int id) const;
  static Eigen::VectorXd subtract_ypda(const Eigen::VectorXd & a, const Eigen::VectorXd & b);

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
