#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
namespace
{
const char * bullet_type_name(const tools::BulletType type)
{
  switch (type) {
    case tools::BulletType::Large:
      return "large";
    case tools::BulletType::GlowingLarge:
      return "glowing_large";
    case tools::BulletType::Small:
    default:
      return "small";
  }
}
}  // namespace

std::vector<int> prioritize_observed_armor_id(
  std::vector<int> ranked_ids, int observed_armor_id)
{
  if (observed_armor_id < 0) {
    return ranked_ids;
  }

  ranked_ids.erase(
    std::remove(ranked_ids.begin(), ranked_ids.end(), observed_armor_id), ranked_ids.end());
  ranked_ids.insert(ranked_ids.begin(), observed_armor_id);
  return ranked_ids;
}

double Aimer::catch_up_horizon_s(
  std::chrono::steady_clock::time_point frame_timestamp,
  std::chrono::steady_clock::time_point now, bool to_now, double delay_time)
{
  constexpr double kDefaultPipelineDt = 0.005;
  constexpr double kMaxWallCatchUpS = 0.05;
  if (!to_now) {
    return kDefaultPipelineDt + delay_time;
  }
  double dt = tools::delta_time(now, frame_timestamp);
  if (!std::isfinite(dt) || dt < 0.0) {
    dt = 0.0;
  }
  if (dt > kMaxWallCatchUpS) {
    dt = kMaxWallCatchUpS;
  }
  return dt + delay_time;
}

Aimer::Aimer(const std::string & config_path)
: left_yaw_offset_(std::nullopt), right_yaw_offset_(std::nullopt)
{
  auto yaml = YAML::LoadFile(config_path);
  yaw_offset_ = yaml["yaw_offset"].as<double>() / 57.3;        // degree to rad
  pitch_offset_ = yaml["pitch_offset"].as<double>() / 57.3;    // degree to rad
  comming_angle_ = yaml["comming_angle"].as<double>() / 57.3;  // degree to rad
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;  // degree to rad
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_ = yaml["low_speed_delay_time"].as<double>();
  decision_speed_ = yaml["decision_speed"].as<double>();
  trajectory_config_.enable_air_resistance_compensation =
    yaml["enable_air_resistance_compensation"]
      ? yaml["enable_air_resistance_compensation"].as<bool>()
      : false;
  trajectory_config_.resistance_k =
    yaml["air_resistance_k"] ? yaml["air_resistance_k"].as<double>() : trajectory_config_.resistance_k;
  trajectory_config_.gravity_mps2 =
    yaml["gravity_mps2"] ? yaml["gravity_mps2"].as<double>() : trajectory_config_.gravity_mps2;
  // 显式弹道模型(ideal|linear_drag|rk4)存在时优先;缺省由旧布尔量映射保持兼容
  if (yaml["ballistic_model"]) {
    const std::string model_str = yaml["ballistic_model"].as<std::string>();
    if (model_str == "ideal") {
      trajectory_config_.model = tools::TrajectoryModel::Ideal;
    } else if (model_str == "linear_drag") {
      trajectory_config_.model = tools::TrajectoryModel::LinearDrag;
    } else if (model_str == "rk4") {
      trajectory_config_.model = tools::TrajectoryModel::Rk4;
    } else {
      tools::logger()->warn(
        "[Aimer] unknown ballistic_model '{}'; falling back to legacy air resistance switch",
        model_str);
    }
  }
  // 弹种与按弹种 k 值表;键缺省时保持 TrajectoryConfig 缺省(回落 resistance_k)
  if (yaml["bullet_type"]) {
    const std::string bullet_str = yaml["bullet_type"].as<std::string>();
    if (bullet_str == "small") {
      trajectory_config_.bullet_type = tools::BulletType::Small;
    } else if (bullet_str == "large") {
      trajectory_config_.bullet_type = tools::BulletType::Large;
    } else if (bullet_str == "glowing_large") {
      trajectory_config_.bullet_type = tools::BulletType::GlowingLarge;
    } else {
      tools::logger()->warn("[Aimer] unknown bullet_type '{}'; using small", bullet_str);
    }
  }
  if (yaml["air_resistance_k_small"]) {
    trajectory_config_.resistance_k_small = yaml["air_resistance_k_small"].as<double>();
  }
  if (yaml["air_resistance_k_large"]) {
    trajectory_config_.resistance_k_large = yaml["air_resistance_k_large"].as<double>();
  }
  if (yaml["air_resistance_k_glowing_large"]) {
    trajectory_config_.resistance_k_glowing_large =
      yaml["air_resistance_k_glowing_large"].as<double>();
  }
  // 校验按弹种 k 表解析后的有效 k 值(与求解器守卫同源),非法时回落 ideal:
  // LinearDrag 需 k>0(闭式解要求),Rk4 允许 k=0(零阻力数值积分)
  const double effective_k = trajectory_config_.effective_resistance_k();
  const auto resolved_model = trajectory_config_.resolved_model();
  const bool invalid_effective_k =
    (resolved_model == tools::TrajectoryModel::LinearDrag && effective_k <= 0.0) ||
    (resolved_model == tools::TrajectoryModel::Rk4 && effective_k < 0.0);
  if (invalid_effective_k) {
    tools::logger()->warn(
      "[Aimer] invalid effective air resistance coefficient {:.6f} for bullet_type {}; falling back "
      "to ideal trajectory",
      effective_k, bullet_type_name(trajectory_config_.bullet_type));
    trajectory_config_.enable_air_resistance_compensation = false;
    trajectory_config_.model = tools::TrajectoryModel::Ideal;
  }
  if (yaml["spin_enter_speed"].IsDefined()) {
    spin_enter_speed_ = yaml["spin_enter_speed"].as<double>();
  }
  if (yaml["spin_exit_speed"].IsDefined()) {
    spin_exit_speed_ = yaml["spin_exit_speed"].as<double>();
  }
  spin_enter_speed_ = std::max(0.0, spin_enter_speed_);
  spin_exit_speed_ = std::clamp(spin_exit_speed_, 0.0, std::max(0.0, spin_enter_speed_ - 1e-3));
  if (yaml["window_hysteresis"].IsDefined()) {
    window_hysteresis_ = std::clamp(yaml["window_hysteresis"].as<double>(), 0.0, 0.5);
  }
  if (yaml["attack_preaim"].IsDefined()) {
    attack_preaim_ = yaml["attack_preaim"].as<bool>();
  }
  if (yaml["preaim_window_deg"].IsDefined()) {
    preaim_window_rad_ = std::clamp(yaml["preaim_window_deg"].as<double>(), 0.0, 60.0) / 57.3;
  }
  if (yaml["degraded_angle_speed"].IsDefined()) {
    degraded_angle_speed_ = std::max(0.0, yaml["degraded_angle_speed"].as<double>());
  }
  if (yaml["fire_shoot_delay_s"].IsDefined()) {
    fire_shoot_delay_s_ = std::clamp(yaml["fire_shoot_delay_s"].as<double>(), 0.0, 0.25);
  }
  if (yaml["left_yaw_offset"].IsDefined() && yaml["right_yaw_offset"].IsDefined()) {
    left_yaw_offset_ = yaml["left_yaw_offset"].as<double>() / 57.3;    // degree to rad
    right_yaw_offset_ = yaml["right_yaw_offset"].as<double>() / 57.3;  // degree to rad
    tools::logger()->info("[Aimer] successfully loading shootmode");
  }
  switch (trajectory_config_.resolved_model()) {
    case tools::TrajectoryModel::Rk4:
      tools::logger()->info(
        "[Aimer] ballistic model: rk4 (bullet_type k={:.6f}, g={:.4f})",
        trajectory_config_.effective_resistance_k(), trajectory_config_.gravity_mps2);
      break;
    case tools::TrajectoryModel::LinearDrag:
      tools::logger()->info(
        "[Aimer] ballistic model: linear_drag (bullet_type k={:.6f}, g={:.4f})",
        trajectory_config_.effective_resistance_k(), trajectory_config_.gravity_mps2);
      break;
    case tools::TrajectoryModel::Ideal:
      tools::logger()->info("[Aimer] ballistic model: ideal");
      break;
  }
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  debug_aim_point = {};
  debug_preview_point = {};
  debug_candidate_points.clear();
  debug_candidate_trajectories.clear();
  debug_fire_inhibited = false;
  if (targets.empty()) {
    spin_mode_ = false;
    debug_spin_mode = false;
    lock_id_ = -1;
    spin_prev_id_ = -1;
    return {false, false, 0, 0};
  }
  auto target = targets.front();

  // 发弹延迟:整车角速度高于 decision_speed 用高弹速档延迟,否则低档;固定靶走低速档
  const double angular_speed = std::abs(target.ekf_x()[7]);
  const double delay_time =
    angular_speed > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  if (bullet_speed < 14) bullet_speed = 23;

  // Catch-up is pipeline latency on the frame clock, not wall minus media PTS.
  const double catch_up_s = catch_up_horizon_s(
    timestamp, std::chrono::steady_clock::now(), to_now, 0.0);
  const auto reference_epoch = timestamp + std::chrono::microseconds(
    static_cast<std::int64_t>(std::llround(catch_up_s * 1e6)));
  const auto future = timestamp + std::chrono::microseconds(
    static_cast<std::int64_t>(std::llround((catch_up_s + delay_time) * 1e6)));
  target.predict(future);

  // 用目标中心粗算一次初始飞行时间 fly_time0，将目标预测到弹丸命中时刻 (future + fly_time0)
  // 再调用 rank_armor_ids() 选板，使 leaving_angle / coming_angle 与 solve_aim_point() 的命中时刻对齐。
  auto impact_target = target;
  auto impact_time = future;
  const Eigen::VectorXd future_ekf_x = target.ekf_x();
  const double coarse_d = std::hypot(future_ekf_x[0], future_ekf_x[2]);
  const tools::Trajectory coarse_traj(
    bullet_speed, coarse_d, future_ekf_x[4], trajectory_config_);
  if (
    !coarse_traj.unsolvable && std::isfinite(coarse_traj.fly_time) &&
    coarse_traj.fly_time > 0.0)
  {
    impact_time = future + std::chrono::microseconds(
      static_cast<std::int64_t>(std::llround(coarse_traj.fly_time * 1e6)));
    impact_target.predict(impact_time);
  }

  const auto ranked_ids = rank_armor_ids(impact_target, timestamp);
  // 非小陀螺且估计角速度处于静止靶 PnP 噪声死区（< 0.8 rad/s）时，
  // 仅在瞄准预测副本上清零自转角速度，避免乘以 fly_time 放大成静止靶 ±0.5° 假提前量晃动；
  // EKF 内部状态保持不变，不影响小陀螺收敛。
  constexpr double kNonSpinOmegaDeadbandRadS = 0.8;
  if (
    !debug_spin_mode && target.name != ArmorName::outpost &&
    std::abs(target.ekf_x()[7]) < kNonSpinOmegaDeadbandRadS)
  {
    target.zero_angular_velocity_for_prediction();
  }
  debug_preview_point = build_preview_point(target, ranked_ids);
  debug_aim_point = debug_preview_point;
  for (const auto armor_id : ranked_ids) {
    AimTrajectory trajectory;
    trajectory.reference_epoch = reference_epoch;
    trajectory.sample_time = future;
    for (std::size_t i = 0; i < trajectory.samples.size(); ++i) {
      auto sample_target = target;
      const auto sample_time = future + std::chrono::microseconds(
        static_cast<int>(i * AimTrajectory::kStepS * 1e6));
      if (i != 0) {
        sample_target.predict(sample_time);
      }
      trajectory.samples[i] = solve_aim_point(
        sample_target, sample_time, bullet_speed, armor_id);
    }
    if (trajectory.samples[0].valid) {
      debug_candidate_points.push_back(trajectory.samples[0]);
      debug_candidate_trajectories.push_back(trajectory);
    }
  }

  if (debug_candidate_points.empty()) {
    return {false, false, 0, 0};
  }

  debug_aim_point = debug_candidate_points.front();

  // 小陀螺控火门控（入窗开启与出窗关断解耦）：
  // 1) 入窗开火判定基于前板精确命中时刻 (future + debug_aim_point.fly_time)，
  //    禁止把防刹不住关火用的 fire_shoot_delay_s_ 提前到入窗边界，否则板未转入
  //    preaim 窗、云台仍在边界等待时就会提前开火；
  // 2) 出窗关火判定再往前预测 fire_shoot_delay_s_，留出拨弹盘刹车惰行提前关断余量。
  if (debug_spin_mode && target.name != ArmorName::outpost) {
    auto open_target = impact_target;
    auto exact_impact_time = impact_time;
    if (std::isfinite(debug_aim_point.fly_time) && debug_aim_point.fly_time > 0.0) {
      open_target = target;
      exact_impact_time = future + std::chrono::microseconds(
        static_cast<std::int64_t>(std::llround(debug_aim_point.fly_time * 1e6)));
      open_target.predict(exact_impact_time);
    }

    auto close_target = open_target;
    if (fire_shoot_delay_s_ > 1e-4) {
      close_target.predict(exact_impact_time + std::chrono::microseconds(
        static_cast<std::int64_t>(std::llround(fire_shoot_delay_s_ * 1e6))));
    }

    const Eigen::VectorXd open_ekf_x = open_target.ekf_x();
    const double open_omega = open_ekf_x[7];
    const double open_center_yaw = std::atan2(open_ekf_x[2], open_ekf_x[0]);
    const auto open_xyza_list = open_target.armor_xyza_list();

    const Eigen::VectorXd close_ekf_x = close_target.ekf_x();
    const double close_center_yaw = std::atan2(close_ekf_x[2], close_ekf_x[0]);
    const auto close_xyza_list = close_target.armor_xyza_list();

    const bool degrade_center =
      degraded_angle_speed_ > 0.0 && std::abs(open_omega) >= degraded_angle_speed_;
    if (degrade_center) {
      bool any_on_ray = false;
      const std::size_t n = std::min(open_xyza_list.size(), close_xyza_list.size());
      for (std::size_t i = 0; i < n; ++i) {
        const double d_open = tools::limit_rad(open_xyza_list[i][3] - open_center_yaw);
        const double d_close = tools::limit_rad(close_xyza_list[i][3] - close_center_yaw);
        if (open_omega > 1e-3) {
          if (d_open >= -leaving_angle_ && d_open <= leaving_angle_ && d_close <= leaving_angle_) {
            any_on_ray = true;
            break;
          }
        } else if (open_omega < -1e-3) {
          if (d_open <= leaving_angle_ && d_open >= -leaving_angle_ && d_close >= -leaving_angle_) {
            any_on_ray = true;
            break;
          }
        } else if (std::abs(d_open) <= leaving_angle_) {
          any_on_ray = true;
          break;
        }
      }
      debug_fire_inhibited = !any_on_ray;
    } else if (
      debug_aim_point.armor_id >= 0 &&
      debug_aim_point.armor_id < static_cast<int>(open_xyza_list.size()) &&
      debug_aim_point.armor_id < static_cast<int>(close_xyza_list.size()))
    {
      const double delta_open =
        tools::limit_rad(open_xyza_list[debug_aim_point.armor_id][3] - open_center_yaw);
      const double delta_close =
        tools::limit_rad(close_xyza_list[debug_aim_point.armor_id][3] - close_center_yaw);
      if (attack_preaim_) {
        if (open_omega > 1e-3) {
          debug_fire_inhibited =
            (delta_open < -preaim_window_rad_ || delta_open > leaving_angle_ ||
             delta_close > leaving_angle_);
        } else if (open_omega < -1e-3) {
          debug_fire_inhibited =
            (delta_open > preaim_window_rad_ || delta_open < -leaving_angle_ ||
             delta_close < -leaving_angle_);
        }
      } else {
        if (open_omega > 1e-3) {
          debug_fire_inhibited =
            (delta_open < -leaving_angle_ || delta_open > leaving_angle_ ||
             delta_close > leaving_angle_);
        } else if (open_omega < -1e-3) {
          debug_fire_inhibited =
            (delta_open > leaving_angle_ || delta_open < -leaving_angle_ ||
             delta_close < -leaving_angle_);
        } else {
          debug_fire_inhibited = std::abs(delta_open) > leaving_angle_;
        }
      }
    }
  }

  return {true, false, debug_aim_point.yaw, debug_aim_point.pitch};
}

const AimTrajectory * Aimer::trajectory_for_armor(int armor_id) const
{
  for (const auto & trajectory : debug_candidate_trajectories) {
    if (trajectory.samples[0].armor_id == armor_id) {
      return &trajectory;
    }
  }
  return nullptr;
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  double yaw_offset;
  if (shoot_mode == io::left_shoot && left_yaw_offset_.has_value()) {
    yaw_offset = left_yaw_offset_.value();
  } else if (shoot_mode == io::right_shoot && right_yaw_offset_.has_value()) {
    yaw_offset = right_yaw_offset_.value();
  } else {
    yaw_offset = yaw_offset_;
  }

  auto command = aim(targets, timestamp, bullet_speed, to_now);
  command.yaw = command.yaw - yaw_offset_ + yaw_offset;

  return command;
}

std::vector<int> Aimer::rank_armor_ids(
  const Target & target, std::chrono::steady_clock::time_point timestamp)
{
  Eigen::VectorXd ekf_x = target.ekf_x();
  std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();
  if (armor_num == 0) return {};

  // 如果装甲板未发生过跳变，则只有当前装甲板的位置已知
  if (!target.jumped) {
    spin_mode_ = false;
    debug_spin_mode = false;
    lock_id_ = -1;
    spin_prev_id_ = -1;
    return {0};
  }

  const double angular_speed = std::abs(ekf_x[7]);
  const bool previous_use_spin_logic = spin_mode_ || target.name == ArmorName::outpost;
  if (spin_mode_) {
    if (angular_speed < spin_exit_speed_) {
      spin_mode_ = false;
    }
  } else if (angular_speed >= spin_enter_speed_) {
    spin_mode_ = true;
  }
  const bool use_spin_logic = spin_mode_ || target.name == ArmorName::outpost;
  if (use_spin_logic != previous_use_spin_logic) {
    lock_id_ = -1;
    spin_prev_id_ = -1;
  }
  debug_spin_mode = use_spin_logic;

  // 整车旋转中心的球坐标yaw
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  if (!use_spin_logic) {
    // 选择在可射击范围内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }

    const bool observed_id_valid =
      target.last_id >= 0 && target.last_id < static_cast<int>(armor_num);
    if (id_list.empty() && !observed_id_valid) {
      lock_id_ = -1;
      return {};
    }

    std::sort(id_list.begin(), id_list.end(), [&](int lhs, int rhs) {
      return std::abs(delta_angle_list[lhs]) < std::abs(delta_angle_list[rhs]);
    });

    // 非小陀螺时，当前观测板是车体相位的唯一可靠锚点。旧 lock_id 可能在
    // 一次短暂误关联后仍指向另一块虚拟板，导致静止靶红框与检测框相隔数百像素。
    // 即便模型面角暂时把观测板排除，也必须将其恢复到首选；其余候选只做回退。
    if (observed_id_valid) {
      lock_id_ = target.last_id;
      return prioritize_observed_armor_id(std::move(id_list), target.last_id);
    }

    lock_id_ = id_list.front();
    return id_list;
  }

  double coming_angle, leaving_angle;
  if (target.name == ArmorName::outpost) {
    coming_angle = 70 / 57.3;
    leaving_angle = 30 / 57.3;
  } else {
    coming_angle = comming_angle_;
    leaving_angle = leaving_angle_;
  }

  // 在小陀螺时，一侧的装甲板不断出现，另一侧的装甲板不断消失，显然前者被打中的概率更高。
  // 引入施密特滞回(window_hysteresis):当前锁定板在 leaving_angle 处放手，已退出的板必须
  // 回到 leaving_angle * (1 - h) 以内才允许重新入选，避免边界来回切板抖动。
  const double leaving_reenter = leaving_angle * (1.0 - window_hysteresis_);
  std::vector<int> id_list;
  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;
    const double leaving_limit = (i == lock_id_) ? leaving_angle : leaving_reenter;
    if (ekf_x[7] > 0 && delta_angle_list[i] < leaving_limit) id_list.push_back(i);
    if (ekf_x[7] < 0 && delta_angle_list[i] > -leaving_limit) id_list.push_back(i);
    if (std::abs(ekf_x[7]) < 1e-3) id_list.push_back(i);
  }

  std::sort(id_list.begin(), id_list.end(), [&](int lhs, int rhs) {
    return std::abs(delta_angle_list[lhs]) < std::abs(delta_angle_list[rhs]);
  });
  id_list.erase(std::unique(id_list.begin(), id_list.end()), id_list.end());

  // 小陀螺防回跳滞回:切到新板后 150ms 内禁止因为 ω 波动/边界抖动跳回刚放掉的旧板,
  // 避免单次切板变成 "旧->新->旧->新" 让云台左右抖两下;正向切向下一块新板不受限。
  constexpr auto kSpinSwitchCooldown = std::chrono::milliseconds(150);
  if (id_list.empty()) {
    lock_id_ = -1;
    spin_prev_id_ = -1;
    return id_list;
  }

  if (
    lock_id_ >= 0 && spin_prev_id_ >= 0 && id_list.front() == spin_prev_id_ &&
    timestamp - spin_switch_time_ < kSpinSwitchCooldown &&
    std::find(id_list.begin(), id_list.end(), lock_id_) != id_list.end())
  {
    id_list.erase(std::remove(id_list.begin(), id_list.end(), lock_id_), id_list.end());
    id_list.insert(id_list.begin(), lock_id_);
  } else if (id_list.front() != lock_id_) {
    spin_prev_id_ = lock_id_;
    lock_id_ = id_list.front();
    spin_switch_time_ = timestamp;
  }
  return id_list;
}

Eigen::Vector4d Aimer::apply_spin_aim_constraint(
  const Target & target, const Eigen::Vector4d & raw_xyza) const
{
  const bool use_spin_logic = spin_mode_ || target.name == ArmorName::outpost;
  if (!use_spin_logic || target.name == ArmorName::outpost) {
    return raw_xyza;
  }

  const Eigen::VectorXd ekf_x = target.ekf_x();
  const double angular_speed = std::abs(ekf_x[7]);
  const bool degrade_center =
    degraded_angle_speed_ > 0.0 && angular_speed >= degraded_angle_speed_;
  if (!degrade_center && !attack_preaim_) {
    return raw_xyza;
  }

  const double center_x = ekf_x[0];
  const double center_y = ekf_x[2];
  const double radius = std::hypot(center_x - raw_xyza[0], center_y - raw_xyza[1]);
  if (!(radius > 1e-4 && std::isfinite(radius))) {
    return raw_xyza;
  }

  const double center_yaw = std::atan2(center_y, center_x);
  const double delta = tools::limit_rad(raw_xyza[3] - center_yaw);
  double clamped_delta = delta;
  if (degrade_center) {
    clamped_delta = 0.0;
  } else if (ekf_x[7] > 1e-3) {
    // 仅对即将进入中心窗的新板（入窗侧）做边界等待预瞄，不钳制退出侧
    clamped_delta = std::max(delta, -preaim_window_rad_);
  } else if (ekf_x[7] < -1e-3) {
    clamped_delta = std::min(delta, preaim_window_rad_);
  } else {
    clamped_delta = std::clamp(delta, -preaim_window_rad_, preaim_window_rad_);
  }
  if (std::abs(clamped_delta - delta) <= 1e-9) {
    return raw_xyza;
  }

  const double clamped_angle = tools::limit_rad(center_yaw + clamped_delta);
  return {
    center_x - radius * std::cos(clamped_angle),
    center_y - radius * std::sin(clamped_angle),
    raw_xyza[2],
    clamped_angle};
}

AimPoint Aimer::build_preview_point(
  const Target & predicted_target, const std::vector<int> & ranked_ids) const
{
  AimPoint preview;
  const auto armor_xyza_list = predicted_target.armor_xyza_list();
  if (armor_xyza_list.empty()) {
    return preview;
  }

  int armor_id = 0;
  if (!ranked_ids.empty()) {
    armor_id = ranked_ids.front();
  }
  armor_id = std::clamp(armor_id, 0, static_cast<int>(armor_xyza_list.size()) - 1);

  preview.valid = !ranked_ids.empty();
  preview.armor_id = armor_id;
  preview.xyza = apply_spin_aim_constraint(predicted_target, armor_xyza_list[armor_id]);
  preview.yaw = std::atan2(preview.xyza.y(), preview.xyza.x()) + yaw_offset_;

  const auto planar_distance =
    std::sqrt(preview.xyza.x() * preview.xyza.x() + preview.xyza.y() * preview.xyza.y());
  if (planar_distance > 1e-6) {
    preview.pitch = std::atan2(preview.xyza.z(), planar_distance);
  }

  return preview;
}

AimPoint Aimer::solve_aim_point(
  const Target & future_target, std::chrono::steady_clock::time_point future, double bullet_speed,
  int armor_id)
{
  AimPoint invalid;
  invalid.armor_id = armor_id;

  const auto armor_xyza_list = future_target.armor_xyza_list();
  if (armor_id < 0 || armor_id >= static_cast<int>(armor_xyza_list.size())) {
    return invalid;
  }

  auto final_xyza = apply_spin_aim_constraint(future_target, armor_xyza_list[armor_id]);
  // 弹道解算:先用几何位置求初始飞行时间,再迭代"预测到命中时刻 → 重解弹道"至收敛。
  // 不补偿时弹丸在飞行时间内下坠,固定靶会系统性偏低。
  auto d0 = std::sqrt(final_xyza.x() * final_xyza.x() + final_xyza.y() * final_xyza.y());
  tools::Trajectory current_traj(bullet_speed, d0, final_xyza.z(), trajectory_config_);
  if (current_traj.unsolvable) {
    tools::logger()->debug(
      "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, final_xyza.z());
    return invalid;
  }

  double prev_fly_time = current_traj.fly_time;
  for (int iter = 0; iter < 10; ++iter) {
    auto iteration_target = future_target;
    const auto predict_time =
      future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    iteration_target.predict(predict_time);

    const auto iteration_xyza_list = iteration_target.armor_xyza_list();
    if (armor_id >= static_cast<int>(iteration_xyza_list.size())) {
      return invalid;
    }

    final_xyza = apply_spin_aim_constraint(iteration_target, iteration_xyza_list[armor_id]);
    const auto d = std::sqrt(final_xyza.x() * final_xyza.x() + final_xyza.y() * final_xyza.y());
    current_traj = tools::Trajectory(bullet_speed, d, final_xyza.z(), trajectory_config_);
    if (current_traj.unsolvable) {
      tools::logger()->debug(
        "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}", iter + 1,
        bullet_speed, d, final_xyza.z());
      return invalid;
    }

    if (std::abs(current_traj.fly_time - prev_fly_time) < 0.001) {
      break;
    }
    prev_fly_time = current_traj.fly_time;
  }

  AimPoint point;
  point.valid = true;
  point.armor_id = armor_id;
  point.xyza = final_xyza;
  point.yaw = std::atan2(final_xyza.y(), final_xyza.x()) + yaw_offset_;
  const auto planar =
    std::sqrt(final_xyza.x() * final_xyza.x() + final_xyza.y() * final_xyza.y());
  const auto geometric_pitch = planar > 1e-6 ? std::atan2(final_xyza.z(), planar) : 0.0;
  point.pitch = current_traj.pitch - pitch_offset_;
  point.fly_time = current_traj.fly_time;
  point.pitch_drop_rad = current_traj.pitch - geometric_pitch;
  return point;
}

std::pair<double, double> assemble_absolute_aim_deg(
  double look_yaw_rad, double look_pitch_rad, double gimbal_yaw_deg, double gimbal_pitch_deg)
{
  const double yaw_rad =
    tools::limit_rad(gimbal_yaw_deg * CV_PI / 180.0 + look_yaw_rad);
  // look_pitch is gimbal-frame z-up (target above gun => positive). Encoder
  // pitch on this robot is down-positive, so subtract look when assembling.
  const double pitch_rad =
    tools::limit_rad(gimbal_pitch_deg * CV_PI / 180.0 - look_pitch_rad);
  return {yaw_rad * 180.0 / CV_PI, pitch_rad * 180.0 / CV_PI};
}

}  // namespace auto_aim
