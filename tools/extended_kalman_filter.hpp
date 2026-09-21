#ifndef TOOLS__EXTENDED_KALMAN_FILTER_HPP
#define TOOLS__EXTENDED_KALMAN_FILTER_HPP

#include <Eigen/Dense>
#include <deque>
#include <functional>
#include <map>

namespace tools
{
class ExtendedKalmanFilter
{
public:
  Eigen::VectorXd x;
  Eigen::MatrixXd P;

  ExtendedKalmanFilter() = default;

  ExtendedKalmanFilter(
    const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a + b; });

  Eigen::VectorXd predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q);

  Eigen::VectorXd predict(
    const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f);

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  // 只读评估观测与当前先验状态的马氏距离 d² = νᵀ S⁻¹ ν(清单 6.2):
  // ν = z_subtract(z, h(x)),S = H·P·Hᵀ + R,使用 S.ldlt().solve() 求解。
  // 非线性观测模型(如装甲板 ypda)经 h 与 z_subtract 传入,保证角度绕差语义与
  // update() 一致。不修改 x/P,仅缓存最近一次的 innovation/S 供关联层查询。
  double compute_mahalanobis(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract);

  double compute_mahalanobis(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R);

  // 最近一次 compute_mahalanobis 的 innovation 与新息协方差。
  // 注意(陷阱):缓存对应的是**最近一次 compute_mahalanobis 调用**,即最后
  // 评估的候选板,不一定是最终被选中的板(序贯评估时每次调用都会覆盖缓存);
  // 调用方若需要"被选中板"的量,须在选中后重新调用 compute_mahalanobis。
  // 另外二者在首次 compute_mahalanobis 之前为空(尺寸 0 的 Eigen 引用),
  // 使用前须判空,避免对未初始化尺寸做运算。
  const Eigen::VectorXd & last_mahalanobis_innovation() const { return mahalanobis_innovation_; }
  const Eigen::MatrixXd & last_mahalanobis_S() const { return mahalanobis_S_; }

  std::map<std::string, double> data;  //卡方检验数据
  std::deque<int> recent_nis_failures{0};
  size_t window_size = 100;
  double last_nis;

private:
  Eigen::MatrixXd I;
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add;
  Eigen::VectorXd mahalanobis_innovation_;
  Eigen::MatrixXd mahalanobis_S_;

  int nees_count_ = 0;
  int nis_count_ = 0;
  int total_count_ = 0;
};

}  // namespace tools

#endif  // TOOLS__EXTENDED_KALMAN_FILTER_HPP