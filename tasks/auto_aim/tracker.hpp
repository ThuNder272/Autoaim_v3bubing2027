#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <limits>
#include <list>
#include <string>
#include <vector>

#include "armor.hpp"
#include "outpost_direction_estimator.hpp"
#include "solver.hpp"
#include "target.hpp"

namespace auto_aim
{
class Tracker
{
public:
  struct DebugSelectionInfo
  {
    int confirmed_armor_id = -1;
    double area_ratio = 0.0;
    double score = 1e10;
    bool keep_last_id = false;
    bool selected_observation_available = false;
    int selected_observation_armor_id = -1;
    bool selected_observation_pnp_valid = false;
    double selected_observation_pnp_error = -1.0;
    bool selected_observation_used_bbox_fallback = false;
    // 本次 EKF 更新消费的装甲板原始(未滤波)世界坐标,用于把观测层污染与
    // 滤波/选择层问题分开定位;无更新帧为 NaN
    double selected_observation_world_x = std::numeric_limits<double>::quiet_NaN();
    double selected_observation_world_y = std::numeric_limits<double>::quiet_NaN();
    double selected_observation_world_z = std::numeric_limits<double>::quiet_NaN();
    // 马氏关联调试信息(清单 6.2/6.3,score 模式下保持默认值 0/false)
    double assoc_d2 = 0.0;
    bool assoc_gate_pass = false;
    // 清单 6.4/6.6:本帧被序贯 update 消费的装甲板数与被拒板数
    // (被拒 = gate 拒绝 + 同槽位冲突落败;score 模式为未被选中的同 ID 候选数;
    // 无候选或初始化帧为 0)。供 Task 5 frame_trace 落盘。
    int n_updated_armors = 0;
    int n_rejected_armors = 0;
  };

  Tracker(
    const std::string & config_path, Solver & solver,
    TrackingFrame tracking_frame = TrackingFrame::gimbal);

  std::string state() const;
  const DebugSelectionInfo & last_selection_info() const;

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true, double gimbal_dpsi_rad = 0.0,
    const Eigen::Matrix3d & gimbal_dR = Eigen::Matrix3d::Identity());

private:
  Solver & solver_;
  TrackingFrame tracking_frame_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  OutpostConfig outpost_config_;
  double keep_last_id_area_ratio_ = 0.90;
  double keep_last_score_margin_rad_ = 0.18;
  double keep_last_distance_margin_m_ = 0.15;
  double target_switch_hold_margin_rad_ = 0.18;
  int target_switch_confirm_frames_ = 2;
  double ekf_process_noise_xy_ = 4.0;
  double ekf_process_noise_yaw_ = 8.0;
  double ekf_process_noise_z_ = 0.4;
  double distance_noise_k_ = 0.0125;
  double pnp_noise_k_ = 2.0;
  // 重建接力:上一滤波器收敛的高度与时间戳(set_target 时注入新滤波器)
  std::optional<double> seeded_height_;
  std::chrono::steady_clock::time_point seeded_height_time_{};
  // 发散确认帧数:半径状态单帧越界不立刻重置(猛推/急停时 PnP 摆动是正常瞬态,
  // 立即重置会把 EKF 速度清零,红框跳到检测框上再前冲)。连续 N 帧越界才判真发散。
  int divergence_confirm_frames_ = 3;
  int divergence_count_ = 0;
  // 装甲板关联模式(清单 6.2/6.3):score(默认,保持现行为)| mahalanobis
  std::string association_mode_ = "score";
  double assoc_gate_chi2_ = 13.277;  // 4 自由度 99% 卡方
  std::string state_;
  Target target_;
  bool has_last_observation_box_ = false;
  cv::Rect last_observation_box_ {};
  DebugSelectionInfo last_selection_info_ {};
  std::chrono::steady_clock::time_point last_timestamp_;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    double gimbal_dpsi_rad = 0.0, const Eigen::Matrix3d & gimbal_dR = Eigen::Matrix3d::Identity());
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
