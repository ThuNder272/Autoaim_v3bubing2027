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
  if (targets.empty()) {
    spin_mode_ = false;
    debug_spin_mode = false;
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

  const auto ranked_ids = rank_armor_ids(target);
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

std::vector<int> Aimer::rank_armor_ids(const Target & target)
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

  // 在小陀螺时，一侧的装甲板不断出现，另一侧的装甲板不断消失，显然前者被打中的概率更高
  std::vector<int> id_list;
  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;
    if (ekf_x[7] > 0 && delta_angle_list[i] < leaving_angle) id_list.push_back(i);
    if (ekf_x[7] < 0 && delta_angle_list[i] > -leaving_angle) id_list.push_back(i);
    if (std::abs(ekf_x[7]) < 1e-3) id_list.push_back(i);
  }

  std::sort(id_list.begin(), id_list.end(), [&](int lhs, int rhs) {
    return std::abs(delta_angle_list[lhs]) < std::abs(delta_angle_list[rhs]);
  });
  id_list.erase(std::unique(id_list.begin(), id_list.end()), id_list.end());
  lock_id_ = -1;
  return id_list;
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
  preview.xyza = armor_xyza_list[armor_id];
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

  auto final_xyza = armor_xyza_list[armor_id];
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

    final_xyza = iteration_xyza_list[armor_id];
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

std::pair<double, double> look_to_relative_command_deg(
  double look_yaw_rad, double look_pitch_rad)
{
  return {look_yaw_rad * 180.0 / CV_PI, -look_pitch_rad * 180.0 / CV_PI};
}

}  // namespace auto_aim
