#ifndef AUTO_AIM__OUTPOST_DIRECTION_ESTIMATOR_HPP
#define AUTO_AIM__OUTPOST_DIRECTION_ESTIMATOR_HPP

#include <cstddef>
#include <vector>

namespace auto_aim
{
enum class OutpostDirection { unknown, stable, counter_clockwise, clockwise };

struct OutpostConfig
{
  double fixed_omega_rad_s = 2.5132741229;
  int direction_window_frames = 30;
  int direction_compare_interval = 3;
  double stable_angle_threshold_rad = 0.005;
  double jump_angle_threshold_rad = 0.4;
  int min_valid_votes = 18;
  double winner_ratio = 0.65;
  double max_abs_height_offset_m = 0.15;

  void validate() const;
};

class OutpostDirectionEstimator
{
public:
  OutpostDirectionEstimator() = default;
  explicit OutpostDirectionEstimator(const OutpostConfig & config);

  OutpostDirection observe(double orient_yaw_rad);
  void reset();
  OutpostDirection direction() const;

private:
  OutpostConfig config_;
  OutpostDirection direction_ = OutpostDirection::unknown;
  std::vector<double> samples_;
};
}  // namespace auto_aim

#endif
