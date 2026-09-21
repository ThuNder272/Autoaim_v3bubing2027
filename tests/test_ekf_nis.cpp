#include <gtest/gtest.h>

#include <random>

#include "tools/extended_kalman_filter.hpp"

namespace
{
// 与 tools/extended_kalman_filter.cpp 中修复后的阈值一致:
// 卡方分布自由度 = 4(观测维数),95% 置信水平分位数。
constexpr double kChi2Dof4_95 = 9.488;

// 常速度模型的离散过程噪声(状态序 [px, py, vx, vy],连续白噪声加速度谱密度 q)
Eigen::MatrixXd constant_velocity_Q(double dt, double q)
{
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(4, 4);
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  Q(0, 0) = q * dt4 / 4;
  Q(0, 2) = q * dt3 / 2;
  Q(2, 0) = q * dt3 / 2;
  Q(2, 2) = q * dt2;
  Q(1, 1) = q * dt4 / 4;
  Q(1, 3) = q * dt3 / 2;
  Q(3, 1) = q * dt3 / 2;
  Q(3, 3) = q * dt2;
  return Q;
}
}  // namespace

// 模型正确 + 高斯噪声的合成线性系统中,NIS 应近似服从自由度 4 的卡方分布,
// 超过 95% 分位数(9.488)的比例应接近 5%(允许 [2%, 10%],清单 6.1)。
TEST(EkfNis, ConsistentFilterNisExceedRateWithinNominalBand)
{
  std::mt19937 rng(20260830u);
  std::normal_distribution<double> std_normal(0.0, 1.0);

  const double dt = 0.01;
  const double q = 8.0;          // 加速度谱密度
  const double sigma_z = 0.1;    // 观测噪声标准差
  const Eigen::MatrixXd F = (Eigen::Matrix4d() << 1, 0, dt, 0,  //
                             0, 1, 0, dt,                       //
                             0, 0, 1, 0,                        //
                             0, 0, 0, 1)
                              .finished();
  const Eigen::MatrixXd Q = constant_velocity_Q(dt, q);
  const Eigen::MatrixXd H = Eigen::Matrix4d::Identity();
  const Eigen::MatrixXd R = sigma_z * sigma_z * Eigen::Matrix4d::Identity();

  // 过程噪声按"加速度增量"采样:cov(G * a) = q * G * G^T 与模型 Q 严格一致
  // (Q 为 CV 模型离散化矩阵,秩 2,不可直接做 Cholesky)
  const Eigen::MatrixXd G = (Eigen::Matrix<double, 4, 2>() <<
    dt * dt / 2, 0,
    0, dt * dt / 2,
    dt, 0,
    0, dt).finished();
  const double sigma_a = std::sqrt(q);

  Eigen::VectorXd x_true(4);
  x_true << 0.0, 0.0, 1.0, -0.5;
  tools::ExtendedKalmanFilter ekf(x_true, Eigen::Matrix4d::Identity());

  const int steps = 3000;  // >= 2000(清单 6.1)
  int nis_fail_count = 0;
  for (int i = 0; i < steps; ++i) {
    Eigen::Vector2d accel(sigma_a * std_normal(rng), sigma_a * std_normal(rng));
    x_true = F * x_true + G * accel;
    ekf.predict(F, Q);

    Eigen::VectorXd z = H * x_true;
    for (int j = 0; j < 4; ++j) z[j] += sigma_z * std_normal(rng);

    ekf.update(z, H, R);
    // data["nis_fail"] 是锁存标志(置 1 后不清零,既有行为),单步判定用滑窗最新元素
    if (!ekf.recent_nis_failures.empty() && ekf.recent_nis_failures.back() == 1)
      nis_fail_count++;
  }

  const double fail_rate = static_cast<double>(nis_fail_count) / steps;
  EXPECT_GE(fail_rate, 0.02) << "nis_fail_count = " << nis_fail_count;
  EXPECT_LE(fail_rate, 0.10) << "nis_fail_count = " << nis_fail_count;
}

// 注入野值的测量应被计为 NIS fail,并进入 recent_nis_failures 滑窗。
// 正常步采用零噪声(innovation 恰为 0,NIS = 0)以保证断言确定性:
// 正确的 95% 阈值下正常帧必须判 pass;只有野值步判 fail。
TEST(EkfNis, OutlierMeasurementCountedAsNisFail)
{
  const Eigen::MatrixXd I4 = Eigen::Matrix4d::Identity();
  tools::ExtendedKalmanFilter ekf(Eigen::Vector4d::Zero(), I4);
  const Eigen::MatrixXd F = I4;
  const Eigen::MatrixXd Q = Eigen::Matrix4d::Zero();
  const Eigen::MatrixXd R = 0.01 * I4;

  for (int i = 0; i < 20; ++i) {
    ekf.predict(F, Q);
    Eigen::VectorXd z = Eigen::Vector4d::Zero();  // 真值保持 0,无噪声
    ekf.update(z, I4, R);
    ASSERT_EQ(ekf.data.at("nis_fail"), 0.0) << "normal step " << i << " misjudged as fail";
  }

  // 注入野值:偏离预测远超观测噪声水平
  ekf.predict(F, Q);
  Eigen::VectorXd z_outlier(4);
  z_outlier << 2.0, -2.0, 2.0, -2.0;
  ekf.update(z_outlier, I4, R);

  EXPECT_EQ(ekf.data.at("nis_fail"), 1.0);
  EXPECT_GT(ekf.data.at("nis"), kChi2Dof4_95);
  ASSERT_FALSE(ekf.recent_nis_failures.empty());
  EXPECT_EQ(ekf.recent_nis_failures.back(), 1);
}

// NIS 必须基于先验 innovation 计算:nu = z - h(x_prior),S = H*P_prior*H^T + R。
// predict() 之后 ekf.x / ekf.P 即先验,可手工算出期望值精确对照。
TEST(EkfNis, NisUsesPriorInnovationAndPriorCovariance)
{
  const Eigen::MatrixXd I4 = Eigen::Matrix4d::Identity();
  const Eigen::MatrixXd F = 2.0 * I4;
  const Eigen::MatrixXd Q = 0.5 * I4;
  Eigen::MatrixXd R = Eigen::Vector4d(1.0, 2.0, 0.5, 4.0).asDiagonal();

  Eigen::VectorXd x0(4);
  x0 << 1.0, -1.0, 0.5, 2.0;
  Eigen::MatrixXd P0 = Eigen::Vector4d(4.0, 3.0, 2.0, 1.0).asDiagonal();
  tools::ExtendedKalmanFilter ekf(x0, P0);

  ekf.predict(F, Q);

  const Eigen::VectorXd x_prior = ekf.x;      // h(x) = H x,H = I
  const Eigen::MatrixXd P_prior = ekf.P;

  Eigen::VectorXd z(4);
  z << 2.0, 1.0, -1.0, 3.0;
  const Eigen::VectorXd innovation = z - x_prior;
  const Eigen::MatrixXd S = P_prior + R;  // H * P_prior * H^T + R
  const double expected_nis = innovation.transpose() * S.inverse() * innovation;

  ekf.update(z, I4, R);

  EXPECT_NEAR(ekf.data.at("nis"), expected_nis, 1e-9);
}
