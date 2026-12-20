#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <list>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "io/cboard.hpp"
#include "io/command.hpp"
#include "target.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid = false;
  int armor_id = -1;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  double yaw = 0.0;
  double pitch = 0.0;
  double fly_time = 0.0;
  // 弹道超抬高角(上正):弹道解算枪口仰角 − 装甲板几何仰角,纯重力/阻力落差的补偿量
  double pitch_drop_rad = 0.0;
};

// Three independent ballistic solves from one target-state estimate, spaced
// by the 100 Hz reference period. Samples retain the selected armor identity.
struct AimTrajectory
{
  static constexpr double kStepS = 0.010;
  // Sample[0] includes intentional prediction lead. The EC extrapolates from
  // reference_epoch, after capture-to-processing catch-up but before that lead.
  std::chrono::steady_clock::time_point reference_epoch {};
  std::chrono::steady_clock::time_point sample_time {};
  std::array<AimPoint, 3> samples {};
};

std::pair<double, double> assemble_absolute_aim_deg(
  double look_yaw_rad, double look_pitch_rad, double gimbal_yaw_deg, double gimbal_pitch_deg);

// Outside confirmed spin mode, the currently observed armor is the only
// trustworthy phase anchor.  Keep it first even when a stale lock_id points
// at another virtual plate.
std::vector<int> prioritize_observed_armor_id(
  std::vector<int> ranked_ids, int observed_armor_id);

class Aimer
{
public:
  AimPoint debug_aim_point;
  AimPoint debug_preview_point;
  std::vector<AimPoint> debug_candidate_points;
  std::vector<AimTrajectory> debug_candidate_trajectories;
  bool debug_spin_mode = false;
  bool debug_fire_inhibited = false;
  explicit Aimer(const std::string & config_path);
  static double catch_up_horizon_s(
    std::chrono::steady_clock::time_point frame_timestamp,
    std::chrono::steady_clock::time_point now, bool to_now, double delay_time);
  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now = true);

  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    io::ShootMode shoot_mode, bool to_now = true);

  const AimTrajectory * trajectory_for_armor(int armor_id) const;

private:
  double yaw_offset_;
  std::optional<double> left_yaw_offset_, right_yaw_offset_;
  double pitch_offset_;
  double comming_angle_;
  double leaving_angle_;
  int lock_id_ = -1;
  int spin_prev_id_ = -1;
  std::chrono::steady_clock::time_point spin_switch_time_{};
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;
  double spin_enter_speed_ = 2.0;
  double spin_exit_speed_ = 1.5;
  double window_hysteresis_ = 0.0;
  bool attack_preaim_ = false;
  double preaim_window_rad_ = 25.0 / 57.3;
  double degraded_angle_speed_ = 0.0;
  double fire_shoot_delay_s_ = 0.0;
  bool spin_mode_ = false;
  tools::TrajectoryConfig trajectory_config_ {};

  std::vector<int> rank_armor_ids(
    const Target & target, std::chrono::steady_clock::time_point timestamp);
  Eigen::Vector4d apply_spin_aim_constraint(
    const Target & target, const Eigen::Vector4d & raw_xyza) const;
  AimPoint build_preview_point(
    const Target & predicted_target, const std::vector<int> & ranked_ids) const;
  AimPoint solve_aim_point(
    const Target & future_target, std::chrono::steady_clock::time_point future, double bullet_speed,
    int armor_id);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
