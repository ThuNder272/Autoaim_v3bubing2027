#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

#include <optional>

namespace tools
{

// 弹道求解模型:
// - Ideal:      无阻力抛体闭式解
// - LinearDrag: 线性空气阻力(dv/dt = -k·v - g·ẑ)闭式解 + 角度扫描/二分
// - Rk4:        同一线性阻力物理的四阶 Runge-Kutta 数值积分求解
//               (RPS [p=dz/dx, u=vx] 状态形式 + QD 步进参数)
enum class TrajectoryModel
{
  Ideal,
  LinearDrag,
  Rk4,
};

// 弹种(用于在 k 值参数表中按弹种选择阻力系数)
enum class BulletType
{
  Small,
  Large,
  GlowingLarge,
};

struct TrajectoryConfig
{
  bool enable_air_resistance_compensation = false;
  double resistance_k = 0.022928514188;
  double gravity_mps2 = 9.7833;

  // 显式模型选择;缺省(std::nullopt)时按旧布尔量映射:false→Ideal,true→LinearDrag。
  // YAML:深层 auto_aim.ballistics.model(ideal|linear_drag|rk4),经 bridge_config
  // 透传为扁平键 ballistic_model;键存在时优先于旧布尔量。
  std::optional<TrajectoryModel> model = std::nullopt;

  // 弹种与按弹种 k 值表(RPS trajectory_compensator.hpp:14-21):
  // 小弹 0.01903 / 大弹 0.00556 / 发光大弹 0.00530。
  // 弹种专用 k 键缺省时回落到 resistance_k,保持既有行为不变。
  BulletType bullet_type = BulletType::Small;
  std::optional<double> resistance_k_small = std::nullopt;
  std::optional<double> resistance_k_large = std::nullopt;
  std::optional<double> resistance_k_glowing_large = std::nullopt;

  // RK4 数值积分参数(默认值取自 QD armor_solver.cpp:51-56)
  double rk4_time_step = 0.003;       // 积分步长 [s]
  int rk4_max_steps = 8000;           // 单次积分步数上限
  double rk4_hit_tolerance_m = 0.02;  // 命中容差 [m]

  // 按弹种取有效阻力系数:弹种专用键缺省时回落 resistance_k
  double effective_resistance_k() const;

  // 显式 model 与旧布尔量映射后的有效模型
  TrajectoryModel resolved_model() const;
};

struct Trajectory
{
  bool unsolvable = true;
  double fly_time = 0.0;
  double pitch = 0.0;  // 抬头为正

  // 缺省使用无阻力抛体模型;旧布尔量开关映射为线性空气阻力模型;
  // 显式设置 model 后按 ideal | linear_drag | rk4 求解。
  // v0 子弹初速度大小,单位:m/s
  // d 目标水平距离,单位:m
  // h 目标竖直高度,单位:m
  Trajectory(const double v0, const double d, const double h, const TrajectoryConfig & config = {});
};

}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP
