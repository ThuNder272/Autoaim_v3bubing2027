#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "tools/trajectory.hpp"

namespace
{
// 重力加速度与 TrajectoryConfig 缺省值一致
constexpr double kGravity = 9.7833;

// 三弹种 k 值(RPS trajectory_compensator.hpp:14-21):
// 小弹 0.01903 / 大弹 0.00556 / 发光大弹 0.00530
constexpr double kSmallK = 0.01903;
constexpr double kLargeK = 0.00556;
constexpr double kGlowingLargeK = 0.00530;

tools::TrajectoryConfig make_config(tools::TrajectoryModel model, double resistance_k)
{
  tools::TrajectoryConfig config;
  config.gravity_mps2 = kGravity;
  config.model = model;
  config.resistance_k = resistance_k;
  return config;
}

// 清单 5.4 测试网格
constexpr double kTestSpeeds[] = {15.0, 23.0, 30.0};
constexpr double kTestDistances[] = {2.0, 5.0, 8.0};
constexpr double kTestHeights[] = {-1.0, 0.0, 2.0};
}  // namespace

// RK4 零阻力 vs ideal 闭式解:pitch 差 < 0.1 mrad(清单 5.4)
TEST(TrajectoryRk4, ZeroDragMatchesIdealClosedForm)
{
  for (const double v0 : kTestSpeeds) {
    for (const double d : kTestDistances) {
      for (const double h : kTestHeights) {
        const tools::Trajectory ideal(v0, d, h, make_config(tools::TrajectoryModel::Ideal, 0.0));
        ASSERT_FALSE(ideal.unsolvable) << "v0=" << v0 << " d=" << d << " h=" << h;

        // 零阻力 RK4(k=0 仍走 RK4 数值积分路径,而非回落 ideal)
        const tools::Trajectory rk4(v0, d, h, make_config(tools::TrajectoryModel::Rk4, 0.0));
        ASSERT_FALSE(rk4.unsolvable) << "v0=" << v0 << " d=" << d << " h=" << h;

        EXPECT_LT(std::abs(rk4.pitch - ideal.pitch), 0.1e-3)
          << "v0=" << v0 << " d=" << d << " h=" << h;
        EXPECT_LT(std::abs(rk4.fly_time - ideal.fly_time), 1e-6)
          << "v0=" << v0 << " d=" << d << " h=" << h;
      }
    }
  }
}

// RK4 线性阻力 vs 现有 linear_drag 二分解:pitch 差 < 0.3 mrad(清单 5.4)
TEST(TrajectoryRk4, LinearDragMatchesBisectionSolver)
{
  for (const double k : {kSmallK, kLargeK}) {
    for (const double v0 : kTestSpeeds) {
      for (const double d : kTestDistances) {
        for (const double h : kTestHeights) {
          const tools::Trajectory bisection(
            v0, d, h, make_config(tools::TrajectoryModel::LinearDrag, k));
          ASSERT_FALSE(bisection.unsolvable)
            << "k=" << k << " v0=" << v0 << " d=" << d << " h=" << h;

          const tools::Trajectory rk4(v0, d, h, make_config(tools::TrajectoryModel::Rk4, k));
          ASSERT_FALSE(rk4.unsolvable)
            << "k=" << k << " v0=" << v0 << " d=" << d << " h=" << h;

          EXPECT_LT(std::abs(rk4.pitch - bisection.pitch), 0.3e-3)
            << "k=" << k << " v0=" << v0 << " d=" << d << " h=" << h;
          EXPECT_LT(std::abs(rk4.fly_time - bisection.fly_time), 1e-3)
            << "k=" << k << " v0=" << v0 << " d=" << d << " h=" << h;
        }
      }
    }
  }
}

// 阻力增大 → 所需 pitch 单调增(清单 5.4)
TEST(TrajectoryRk4, PitchIncreasesMonotonicallyWithDrag)
{
  const double v0 = 23.0;
  const double d = 8.0;
  const double h = 0.0;
  const std::vector<double> ks = {0.0, kLargeK, kSmallK, 0.1};

  double prev_pitch = -1.0;
  for (const double k : ks) {
    const tools::Trajectory trajectory(v0, d, h, make_config(tools::TrajectoryModel::Rk4, k));
    ASSERT_FALSE(trajectory.unsolvable) << "k=" << k;
    EXPECT_GT(trajectory.pitch, prev_pitch) << "k=" << k;
    prev_pitch = trajectory.pitch;
  }
}

// RK4 步数上限生效且不发散(清单 5.4):
// k=0.01903、v0=15 时命中 350m 所需飞行时间超过 max_steps·time_step = 24s,
// 所有俯仰角的积分都应触及步数上限并判不可解,输出保持有限值。
TEST(TrajectoryRk4, MaxStepsCapPreventsDivergence)
{
  const tools::Trajectory trajectory(15.0, 350.0, 0.0, make_config(tools::TrajectoryModel::Rk4, kSmallK));
  EXPECT_TRUE(trajectory.unsolvable);
  EXPECT_TRUE(std::isfinite(trajectory.pitch));
  EXPECT_TRUE(std::isfinite(trajectory.fly_time));
}

// k 值参数表:按弹种取值,弹种专用键缺省时回落 resistance_k(清单 5.2)
TEST(TrajectoryConfigTest, BulletTypeKTable)
{
  tools::TrajectoryConfig defaults;
  // 缺省值逐字核对:旧键行为不变 + RK4 参数(QD armor_solver.cpp:51-56)
  EXPECT_FALSE(defaults.model.has_value());
  EXPECT_EQ(defaults.bullet_type, tools::BulletType::Small);
  EXPECT_DOUBLE_EQ(defaults.resistance_k, 0.022928514188);
  EXPECT_DOUBLE_EQ(defaults.gravity_mps2, 9.7833);
  EXPECT_DOUBLE_EQ(defaults.rk4_time_step, 0.003);
  EXPECT_EQ(defaults.rk4_max_steps, 8000);
  EXPECT_DOUBLE_EQ(defaults.rk4_hit_tolerance_m, 0.02);
  // 新键全缺省 → 有效 k 就是 resistance_k(行为不变)
  EXPECT_DOUBLE_EQ(defaults.effective_resistance_k(), defaults.resistance_k);

  tools::TrajectoryConfig table;
  table.resistance_k = 0.022928514188;
  table.resistance_k_small = kSmallK;
  table.resistance_k_large = kLargeK;
  table.resistance_k_glowing_large = kGlowingLargeK;
  EXPECT_DOUBLE_EQ(table.effective_resistance_k(), kSmallK);  // 缺省弹种 = 小弹
  table.bullet_type = tools::BulletType::Large;
  EXPECT_DOUBLE_EQ(table.effective_resistance_k(), kLargeK);
  table.bullet_type = tools::BulletType::GlowingLarge;
  EXPECT_DOUBLE_EQ(table.effective_resistance_k(), kGlowingLargeK);

  // 只配置部分弹种时,未配置的弹种回落 resistance_k
  tools::TrajectoryConfig partial;
  partial.resistance_k_large = kLargeK;
  EXPECT_DOUBLE_EQ(partial.effective_resistance_k(), partial.resistance_k);  // Small 缺省
  partial.bullet_type = tools::BulletType::Large;
  EXPECT_DOUBLE_EQ(partial.effective_resistance_k(), kLargeK);
}

// 模型选择:旧布尔量映射保持兼容,显式 model 存在时优先(清单 5.1)
TEST(TrajectoryConfigTest, LegacyBoolMappingAndExplicitModelPriority)
{
  const double v0 = 23.0;
  const double d = 8.0;
  const double h = 0.0;
  const double k = kSmallK;

  tools::TrajectoryConfig legacy_off;  // bool=false → Ideal
  legacy_off.resistance_k = k;
  tools::TrajectoryConfig legacy_on = legacy_off;  // bool=true → LinearDrag
  legacy_on.enable_air_resistance_compensation = true;

  tools::TrajectoryConfig explicit_ideal = legacy_on;  // 显式 ideal 压过 bool=true
  explicit_ideal.model = tools::TrajectoryModel::Ideal;
  tools::TrajectoryConfig explicit_linear = legacy_off;  // 显式 linear_drag 压过 bool=false
  explicit_linear.model = tools::TrajectoryModel::LinearDrag;
  tools::TrajectoryConfig explicit_rk4 = legacy_off;  // 显式 rk4 压过 bool=false
  explicit_rk4.model = tools::TrajectoryModel::Rk4;

  EXPECT_EQ(legacy_off.resolved_model(), tools::TrajectoryModel::Ideal);
  EXPECT_EQ(legacy_on.resolved_model(), tools::TrajectoryModel::LinearDrag);
  EXPECT_EQ(explicit_ideal.resolved_model(), tools::TrajectoryModel::Ideal);
  EXPECT_EQ(explicit_linear.resolved_model(), tools::TrajectoryModel::LinearDrag);
  EXPECT_EQ(explicit_rk4.resolved_model(), tools::TrajectoryModel::Rk4);

  const tools::Trajectory off(v0, d, h, legacy_off);
  const tools::Trajectory on(v0, d, h, legacy_on);
  const tools::Trajectory force_ideal(v0, d, h, explicit_ideal);
  const tools::Trajectory force_linear(v0, d, h, explicit_linear);
  const tools::Trajectory force_rk4(v0, d, h, explicit_rk4);

  ASSERT_FALSE(off.unsolvable);
  ASSERT_FALSE(on.unsolvable);
  ASSERT_FALSE(force_ideal.unsolvable);
  ASSERT_FALSE(force_linear.unsolvable);
  ASSERT_FALSE(force_rk4.unsolvable);

  // 显式 model 优先于旧布尔量:与对应旧路径逐位一致
  EXPECT_DOUBLE_EQ(force_ideal.pitch, off.pitch);
  EXPECT_DOUBLE_EQ(force_linear.pitch, on.pitch);
  // k>0 时线性阻力与 ideal 结果可分,证明 bool=true 路径确实生效
  EXPECT_GT(std::abs(on.pitch - off.pitch), 1e-6);
  // rk4 与 linear_drag 同一阻力物理,数值解一致且不同于 ideal(证明 rk4 生效)
  EXPECT_NEAR(force_rk4.pitch, on.pitch, 0.3e-3);
  EXPECT_GT(std::abs(force_rk4.pitch - off.pitch), 1e-6);
}

// 弹种 k 表在线性阻力求解路径同样生效(此前 solve_linear_drag_trajectory 直读
// resistance_k,配置弹种 k 会被静默忽略)
TEST(TrajectoryConfigTest, BulletTypeKAppliesToLinearDragSolver)
{
  const double v0 = 23.0;
  const double d = 8.0;
  const double h = 0.0;

  // 旧布尔量路径 + 弹种 k:结果与直接配置相同 k 逐位一致
  tools::TrajectoryConfig via_table;
  via_table.enable_air_resistance_compensation = true;
  via_table.resistance_k = 0.022928514188;  // 未被弹种 k 覆盖时的缺省值
  via_table.bullet_type = tools::BulletType::Large;
  via_table.resistance_k_large = kLargeK;

  tools::TrajectoryConfig direct;
  direct.enable_air_resistance_compensation = true;
  direct.resistance_k = kLargeK;

  const tools::Trajectory table_result(v0, d, h, via_table);
  const tools::Trajectory direct_result(v0, d, h, direct);
  ASSERT_FALSE(table_result.unsolvable);
  ASSERT_FALSE(direct_result.unsolvable);
  EXPECT_DOUBLE_EQ(table_result.pitch, direct_result.pitch);
  EXPECT_DOUBLE_EQ(table_result.fly_time, direct_result.fly_time);

  // 与缺省 k(small 无专用键 → 回落 resistance_k=0.0229)结果可分,证明弹种 k 确实生效
  tools::TrajectoryConfig fallback = via_table;
  fallback.bullet_type = tools::BulletType::Small;
  const tools::Trajectory fallback_result(v0, d, h, fallback);
  ASSERT_FALSE(fallback_result.unsolvable);
  EXPECT_GT(std::abs(fallback_result.pitch - table_result.pitch), 1e-6);

  // 显式 model=linear_drag + resistance_k=0 + 弹种 k:有效 k 来自弹种表,可解且一致
  tools::TrajectoryConfig explicit_model = via_table;
  explicit_model.model = tools::TrajectoryModel::LinearDrag;
  explicit_model.resistance_k = 0.0;
  const tools::Trajectory explicit_result(v0, d, h, explicit_model);
  ASSERT_FALSE(explicit_result.unsolvable);
  EXPECT_DOUBLE_EQ(explicit_result.pitch, direct_result.pitch);
}
