#include "extended_kalman_filter.hpp"

#include <numeric>

namespace tools
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add)
: x(x0), P(P0), I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())), x_add(x_add)
{
  data["residual_yaw"] = 0.0;
  data["residual_pitch"] = 0.0;
  data["residual_distance"] = 0.0;
  data["residual_angle"] = 0.0;
  data["nis"] = 0.0;
  data["nees"] = 0.0;
  data["nis_fail"] = 0.0;
  data["nees_fail"] = 0.0;
  data["recent_nis_failures"] = 0.0;
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  P = F * P * F.transpose() + Q;
  x = f(x);
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  Eigen::VectorXd x_prior = x;
  Eigen::MatrixXd P_prior = P;

  // 先验 innovation 与新息协方差 S(必须在状态/协方差更新之前计算,清单 6.1):
  // nu = z - h(x_prior),S = H * P_prior * H^T + R
  Eigen::VectorXd innovation = z_subtract(z, h(x_prior));
  Eigen::MatrixXd S = H * P_prior * H.transpose() + R;
  Eigen::MatrixXd S_inv = S.inverse();
  Eigen::MatrixXd K = P_prior * H.transpose() * S_inv;

  // Stable Compution of the Posterior Covariance
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  P = (I - K * H) * P_prior * (I - K * H).transpose() + K * R * K.transpose();

  x = x_add(x, K * innovation);

  /// 卡方检验
  Eigen::VectorXd residual = z_subtract(z, h(x));
  double nis = innovation.transpose() * S_inv * innovation;
  double nees = (x - x_prior).transpose() * P.inverse() * (x - x_prior);

  // 卡方检验阈值(清单 6.1):观测维数 = 4,置信水平 95%,
  // 4 自由度卡方分布 95% 分位数为 9.488(99% 为 13.277)。
  // 旧值 0.711 实为 4 自由度 5% 下分位数,导致几乎所有正常帧被计为 fail。
  constexpr double kChi2Dof4_95 = 9.488;
  // NEES 此处为基于状态修正量的 4 自由度卡方统计量,与 NIS 取同源阈值。
  constexpr double nees_threshold = kChi2Dof4_95;

  if (nis > kChi2Dof4_95) nis_count_++, data["nis_fail"] = 1;
  if (nees > nees_threshold) nees_count_++, data["nees_fail"] = 1;
  total_count_++;
  last_nis = nis;

  recent_nis_failures.push_back(nis > kChi2Dof4_95 ? 1 : 0);

  if (recent_nis_failures.size() > window_size) {
    recent_nis_failures.pop_front();
  }

  int recent_failures = std::accumulate(recent_nis_failures.begin(), recent_nis_failures.end(), 0);
  double recent_rate = static_cast<double>(recent_failures) / recent_nis_failures.size();

  data["residual_yaw"] = residual[0];
  data["residual_pitch"] = residual[1];
  data["residual_distance"] = residual[2];
  data["residual_angle"] = residual[3];
  data["nis"] = nis;
  data["nees"] = nees;
  data["recent_nis_failures"] = recent_rate;

  return x;
}

double ExtendedKalmanFilter::compute_mahalanobis(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  // 先验语义(与 update 的 NIS 一致,清单 6.2):基于当前先验状态/协方差评估,
  // 不执行状态/协方差更新。
  Eigen::VectorXd innovation = z_subtract(z, h(x));
  Eigen::MatrixXd S = H * P * H.transpose() + R;

  mahalanobis_innovation_ = innovation;
  mahalanobis_S_ = S;

  // 参考 QD calculateMahalanobisDistance:用 ldlt 求解避免显式求逆
  return (innovation.transpose() * S.ldlt().solve(innovation))(0, 0);
}

double ExtendedKalmanFilter::compute_mahalanobis(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R)
{
  return compute_mahalanobis(
    z, H, R, [&](const Eigen::VectorXd & x_) { return H * x_; },
    [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });
}

}  // namespace tools