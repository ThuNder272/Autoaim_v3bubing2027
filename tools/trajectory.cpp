#include "trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace tools
{
namespace
{
constexpr double kMinRangeM = 1e-6;
constexpr double kMinSpeedMps = 1e-6;
constexpr double kMinDragK = 1e-8;
constexpr double kResidualToleranceM = 1e-4;
constexpr int kAngleSamples = 512;
constexpr int kBisectionIterations = 60;
constexpr double kRk4PitchLimit = 85.0 * M_PI / 180.0;  // RK4 俯仰扫描范围 ±85°
constexpr int kRk4ScanSamples = 128;
constexpr double kRk4PitchBracketTol = 1e-9;  // 二分终止时的俯仰区间宽度 [rad]

bool solve_ideal_trajectory(
  const double v0, const double d, const double h, const double gravity_mps2, Trajectory & trajectory)
{
  if (v0 <= kMinSpeedMps || d < 0.0 || gravity_mps2 <= 0.0) {
    trajectory.unsolvable = true;
    return false;
  }

  const double effective_d = std::max(d, kMinRangeM);
  const double a = gravity_mps2 * effective_d * effective_d / (2.0 * v0 * v0);
  const double b = -effective_d;
  const double c = a + h;
  const double delta = b * b - 4.0 * a * c;

  if (delta < 0.0) {
    trajectory.unsolvable = true;
    return false;
  }

  const double tan_pitch_1 = (-b + std::sqrt(delta)) / (2.0 * a);
  const double tan_pitch_2 = (-b - std::sqrt(delta)) / (2.0 * a);
  const double pitch_1 = std::atan(tan_pitch_1);
  const double pitch_2 = std::atan(tan_pitch_2);
  const double t_1 = effective_d / (v0 * std::cos(pitch_1));
  const double t_2 = effective_d / (v0 * std::cos(pitch_2));

  trajectory.unsolvable = false;
  trajectory.pitch = (t_1 < t_2) ? pitch_1 : pitch_2;
  trajectory.fly_time = (t_1 < t_2) ? t_1 : t_2;
  return true;
}

bool linear_drag_height(
  const double pitch, const double v0, const double d, const double h, const double resistance_k,
  const double gravity_mps2, double & residual)
{
  const double cos_pitch = std::cos(pitch);
  if (cos_pitch <= kMinSpeedMps) {
    return false;
  }

  const double normalized_range = resistance_k * d / (v0 * cos_pitch);
  if (normalized_range >= 1.0 - 1e-9) {
    return false;
  }

  const double predicted_h =
    (resistance_k * v0 * std::sin(pitch) + gravity_mps2) * resistance_k * d /
      (resistance_k * resistance_k * v0 * cos_pitch) +
    gravity_mps2 * std::log1p(-normalized_range) / (resistance_k * resistance_k);
  residual = predicted_h - h;
  return std::isfinite(residual);
}

std::optional<double> linear_drag_fly_time(
  const double pitch, const double v0, const double d, const double resistance_k)
{
  const double cos_pitch = std::cos(pitch);
  if (cos_pitch <= kMinSpeedMps) {
    return std::nullopt;
  }

  const double normalized_range = resistance_k * d / (v0 * cos_pitch);
  if (normalized_range >= 1.0 - 1e-9) {
    return std::nullopt;
  }

  const double fly_time = -std::log1p(-normalized_range) / resistance_k;
  if (!std::isfinite(fly_time) || fly_time <= 0.0) {
    return std::nullopt;
  }
  return fly_time;
}

bool solve_linear_drag_trajectory(
  const double v0, const double d, const double h, const TrajectoryConfig & config, Trajectory & trajectory)
{
  // 按弹种 k 表解析有效 k 值(弹种专用键缺省时回落 resistance_k),与构造函数分派守卫同源
  const double resistance_k = config.effective_resistance_k();
  if (v0 <= kMinSpeedMps || d < 0.0 || config.gravity_mps2 <= 0.0 || resistance_k <= kMinDragK) {
    trajectory.unsolvable = true;
    return false;
  }

  const double effective_d = std::max(d, kMinRangeM);
  const double normalized_limit = resistance_k * effective_d / v0;
  if (normalized_limit >= 1.0 - 1e-9) {
    trajectory.unsolvable = true;
    return false;
  }

  const double max_pitch_abs = std::acos(std::clamp(normalized_limit + 1e-6, -1.0, 1.0));
  const double min_pitch = -max_pitch_abs;
  const double max_pitch = max_pitch_abs;

  std::vector<double> candidate_pitches;
  auto add_candidate = [&](const double pitch) {
    for (const double existing : candidate_pitches) {
      if (std::abs(existing - pitch) < 1e-4) {
        return;
      }
    }
    candidate_pitches.push_back(pitch);
  };

  bool have_prev = false;
  double prev_pitch = 0.0;
  double prev_residual = 0.0;
  for (int index = 0; index <= kAngleSamples; ++index) {
    const double ratio = static_cast<double>(index) / static_cast<double>(kAngleSamples);
    const double pitch = min_pitch + (max_pitch - min_pitch) * ratio;
    double residual = 0.0;
    const bool valid = linear_drag_height(
      pitch, v0, effective_d, h, resistance_k, config.gravity_mps2, residual);
    if (!valid) {
      have_prev = false;
      continue;
    }

    if (std::abs(residual) <= kResidualToleranceM) {
      add_candidate(pitch);
    }

    if (have_prev && ((prev_residual < 0.0 && residual > 0.0) || (prev_residual > 0.0 && residual < 0.0))) {
      double left_pitch = prev_pitch;
      double right_pitch = pitch;
      double left_residual = prev_residual;
      double right_residual = residual;
      for (int iter = 0; iter < kBisectionIterations; ++iter) {
        const double mid_pitch = 0.5 * (left_pitch + right_pitch);
        double mid_residual = 0.0;
        if (
          !linear_drag_height(
            mid_pitch, v0, effective_d, h, resistance_k, config.gravity_mps2, mid_residual))
        {
          break;
        }
        if (std::abs(mid_residual) <= kResidualToleranceM) {
          left_pitch = mid_pitch;
          right_pitch = mid_pitch;
          break;
        }
        if ((left_residual < 0.0 && mid_residual > 0.0) || (left_residual > 0.0 && mid_residual < 0.0)) {
          right_pitch = mid_pitch;
          right_residual = mid_residual;
        } else {
          left_pitch = mid_pitch;
          left_residual = mid_residual;
        }
      }
      add_candidate(0.5 * (left_pitch + right_pitch));
    }

    have_prev = true;
    prev_pitch = pitch;
    prev_residual = residual;
  }

  double best_pitch = 0.0;
  double best_fly_time = std::numeric_limits<double>::infinity();
  for (const double pitch : candidate_pitches) {
    const auto fly_time = linear_drag_fly_time(pitch, v0, effective_d, resistance_k);
    if (!fly_time.has_value()) {
      continue;
    }
    if (fly_time.value() < best_fly_time) {
      best_fly_time = fly_time.value();
      best_pitch = pitch;
    }
  }

  if (!std::isfinite(best_fly_time)) {
    trajectory.unsolvable = true;
    return false;
  }

  trajectory.unsolvable = false;
  trajectory.pitch = best_pitch;
  trajectory.fly_time = best_fly_time;
  return true;
}

// ---- RK4 数值积分求解(TrajectoryModel::Rk4) ----

struct Rk4Flight
{
  double fly_time = 0.0;  // 到达 x=d 竖直平面的时刻 [s]
  double height = 0.0;    // 到达 x=d 竖直平面时的高度 z [m]
};

// 自原点沿给定俯仰角积分至 x=d 平面。
// 状态与积分形式移植 RPS trajectory_compensator.hpp:35-113 的 [p=dz/dx, u=vx] 四阶
// Runge-Kutta;阻力项与仓内 linear_drag 闭式解同物理(dv/dt = -k·v - g·ẑ),对应
// du/dt = -k·u、dp/dt = -g/u;步长/步数上限/命中容差取自 QD armor_solver.cpp:51-56。
// 零阻力(k=0)时该系统退化为理想抛体,用于与 ideal 闭式解交叉验证。
std::optional<Rk4Flight> rk4_fly_time(
  const double pitch, const double v0, const double d, const TrajectoryConfig & config,
  const double resistance_k)
{
  const double dt = std::max(1e-4, config.rk4_time_step);
  double u = v0 * std::cos(pitch);  // u = vx
  double p = std::tan(pitch);       // p = dz/dx
  double x = 0.0;
  double z = 0.0;
  double t = 0.0;
  if (u <= kMinSpeedMps) {
    return std::nullopt;  // 近垂直发射,无法水平前进
  }

  // 状态导数 [du/dt, dp/dt, dx/dt, dz/dt];u 必须保持为正,否则 dp/dt = -g/u 发散
  const auto deriv = [&](const double u_stage, const double p_stage, std::array<double, 4> & out) {
    if (!(u_stage > kMinSpeedMps) || !std::isfinite(u_stage) || !std::isfinite(p_stage)) {
      return false;
    }
    out[0] = -resistance_k * u_stage;         // du/dt = -k·u
    out[1] = -config.gravity_mps2 / u_stage;  // dp/dt = -g/u
    out[2] = u_stage;                         // dx/dt = u
    out[3] = p_stage * u_stage;               // dz/dt = p·u
    return true;
  };

  for (int step = 0; step < config.rk4_max_steps; ++step) {
    const double x_prev = x;
    const double z_prev = z;
    const double t_prev = t;

    std::array<double, 4> k1 {}, k2 {}, k3 {}, k4 {};
    if (!deriv(u, p, k1)) return std::nullopt;
    if (!deriv(u + 0.5 * dt * k1[0], p + 0.5 * dt * k1[1], k2)) return std::nullopt;
    if (!deriv(u + 0.5 * dt * k2[0], p + 0.5 * dt * k2[1], k3)) return std::nullopt;
    if (!deriv(u + dt * k3[0], p + dt * k3[1], k4)) return std::nullopt;

    u += dt * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]) / 6.0;
    p += dt * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]) / 6.0;
    x += dt * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]) / 6.0;
    z += dt * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]) / 6.0;
    t += dt;

    if (x >= d) {
      // 线性插值精确命中 x=d 平面(单步内 x 单调递增)
      const double ratio = (d - x_prev) / (x - x_prev);
      Rk4Flight flight;
      flight.fly_time = t_prev + ratio * (t - t_prev);
      flight.height = z_prev + ratio * (z - z_prev);
      if (std::isfinite(flight.fly_time) && std::isfinite(flight.height)) {
        return flight;
      }
      return std::nullopt;
    }
  }
  return std::nullopt;  // 步数上限内未到达目标平面
}

bool solve_rk4_trajectory(
  const double v0, const double d, const double h, const TrajectoryConfig & config, Trajectory & trajectory)
{
  const double resistance_k = config.effective_resistance_k();
  if (v0 <= kMinSpeedMps || d < 0.0 || resistance_k < 0.0 || config.gravity_mps2 <= 0.0) {
    trajectory.unsolvable = true;
    return false;
  }

  const double effective_d = std::max(d, kMinRangeM);
  const double scan_step = (2.0 * kRk4PitchLimit) / static_cast<double>(kRk4ScanSamples);

  struct Candidate
  {
    double pitch;
    double fly_time;
  };
  std::vector<Candidate> candidates;

  auto add_candidate = [&](const double pitch) {
    for (const auto & existing : candidates) {
      if (std::abs(existing.pitch - pitch) < 1e-6) {
        return;
      }
    }
    const auto flight = rk4_fly_time(pitch, v0, effective_d, config, resistance_k);
    if (
      flight.has_value() && flight->fly_time > 0.0 &&
      std::abs(flight->height - h) <= config.rk4_hit_tolerance_m) {
      candidates.push_back({pitch, flight->fly_time});
    }
  };

  // 在残差变号区间内二分求根(left_residual 与 right 端残差异号)
  auto bisect_between = [&](const double left_pitch, const double right_pitch, double left_residual) {
    double left = left_pitch;
    double right = right_pitch;
    for (int iter = 0; iter < kBisectionIterations && (right - left) > kRk4PitchBracketTol; ++iter) {
      const double mid = 0.5 * (left + right);
      const auto flight = rk4_fly_time(mid, v0, effective_d, config, resistance_k);
      if (!flight.has_value()) {
        return;
      }
      const double mid_residual = flight->height - h;
      if ((left_residual < 0.0 && mid_residual >= 0.0) || (left_residual > 0.0 && mid_residual <= 0.0)) {
        right = mid;
      } else {
        left = mid;
        left_residual = mid_residual;
      }
    }
    add_candidate(0.5 * (left + right));
  };

  // 与 linear_drag 求解器同构:俯仰角扫描找残差变号 → 二分求根 → 取飞行时间最短的根
  bool have_prev = false;
  double prev_pitch = 0.0;
  double prev_residual = 0.0;
  for (int index = 0; index <= kRk4ScanSamples; ++index) {
    const double pitch = -kRk4PitchLimit + static_cast<double>(index) * scan_step;
    const auto flight = rk4_fly_time(pitch, v0, effective_d, config, resistance_k);
    if (!flight.has_value()) {
      have_prev = false;
      continue;
    }
    const double residual = flight->height - h;

    if (std::abs(residual) <= kResidualToleranceM) {
      add_candidate(pitch);
    }

    if (have_prev && ((prev_residual < 0.0 && residual >= 0.0) || (prev_residual > 0.0 && residual <= 0.0))) {
      bisect_between(prev_pitch, pitch, prev_residual);
    }

    have_prev = true;
    prev_pitch = pitch;
    prev_residual = residual;
  }

  double best_pitch = 0.0;
  double best_fly_time = std::numeric_limits<double>::infinity();
  for (const auto & candidate : candidates) {
    if (candidate.fly_time < best_fly_time) {
      best_fly_time = candidate.fly_time;
      best_pitch = candidate.pitch;
    }
  }

  if (!std::isfinite(best_fly_time)) {
    trajectory.unsolvable = true;
    return false;
  }

  trajectory.unsolvable = false;
  trajectory.pitch = best_pitch;
  trajectory.fly_time = best_fly_time;
  return true;
}
}  // namespace

double TrajectoryConfig::effective_resistance_k() const
{
  switch (bullet_type) {
    case BulletType::Large:
      return resistance_k_large.value_or(resistance_k);
    case BulletType::GlowingLarge:
      return resistance_k_glowing_large.value_or(resistance_k);
    case BulletType::Small:
    default:
      return resistance_k_small.value_or(resistance_k);
  }
}

TrajectoryModel TrajectoryConfig::resolved_model() const
{
  return model.value_or(
    enable_air_resistance_compensation ? TrajectoryModel::LinearDrag : TrajectoryModel::Ideal);
}

Trajectory::Trajectory(const double v0, const double d, const double h, const TrajectoryConfig & config)
{
  switch (config.resolved_model()) {
    case TrajectoryModel::Rk4:
      if (config.effective_resistance_k() >= 0.0) {
        solve_rk4_trajectory(v0, d, h, config, *this);
        return;
      }
      break;  // k 值非法时回落 ideal,与 linear_drag 路径的容错一致
    case TrajectoryModel::LinearDrag:
      if (config.effective_resistance_k() > kMinDragK) {
        solve_linear_drag_trajectory(v0, d, h, config, *this);
        return;
      }
      break;  // k 值非法时回落 ideal,与既有行为一致
    case TrajectoryModel::Ideal:
      break;
  }
  solve_ideal_trajectory(v0, d, h, config.gravity_mps2, *this);
}

}  // namespace tools
