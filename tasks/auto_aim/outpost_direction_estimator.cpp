#include "outpost_direction_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace auto_aim
{
void OutpostConfig::validate() const
{
  const int comparisons = direction_window_frames - direction_compare_interval;
  if (!std::isfinite(fixed_omega_rad_s) || fixed_omega_rad_s <= 0.0 ||
      direction_window_frames <= direction_compare_interval ||
      direction_compare_interval <= 0 ||
      !std::isfinite(stable_angle_threshold_rad) || stable_angle_threshold_rad < 0.0 ||
      !std::isfinite(jump_angle_threshold_rad) ||
      jump_angle_threshold_rad <= stable_angle_threshold_rad ||
      min_valid_votes <= 0 || min_valid_votes > comparisons ||
      !std::isfinite(winner_ratio) || winner_ratio <= 0.5 || winner_ratio > 1.0 ||
      !std::isfinite(max_abs_height_offset_m) || max_abs_height_offset_m <= 0.0) {
    throw std::invalid_argument("invalid auto_aim.outpost configuration");
  }
}

OutpostDirectionEstimator::OutpostDirectionEstimator(const OutpostConfig & config) : config_(config)
{
  config_.validate();
  samples_.reserve(static_cast<std::size_t>(config_.direction_window_frames));
}

OutpostDirection OutpostDirectionEstimator::observe(double yaw)
{
  if (!std::isfinite(yaw) ||
      direction_ == OutpostDirection::clockwise ||
      direction_ == OutpostDirection::counter_clockwise) {
    return direction_;
  }
  samples_.push_back(yaw);
  if (static_cast<int>(samples_.size()) < config_.direction_window_frames) return direction_;

  int stable = 0;
  int ccw = 0;
  int cw = 0;
  for (int i = config_.direction_compare_interval;
       i < static_cast<int>(samples_.size()); ++i) {
    const double diff = std::remainder(
      samples_[i] - samples_[i - config_.direction_compare_interval],
      2.0 * std::numbers::pi);
    if (std::abs(diff) > config_.jump_angle_threshold_rad) continue;
    if (diff > config_.stable_angle_threshold_rad) ++ccw;
    else if (diff < -config_.stable_angle_threshold_rad) ++cw;
    else ++stable;
  }

  const int valid = stable + ccw + cw;
  const int winner = std::max({stable, ccw, cw});
  const int winner_count = (stable == winner) + (ccw == winner) + (cw == winner);
  direction_ = OutpostDirection::unknown;
  if (valid >= config_.min_valid_votes && winner_count == 1 &&
      static_cast<double>(winner) / valid >= config_.winner_ratio) {
    direction_ = winner == stable
                   ? OutpostDirection::stable
                   : winner == ccw ? OutpostDirection::counter_clockwise
                                   : OutpostDirection::clockwise;
  }
  samples_.clear();
  return direction_;
}

void OutpostDirectionEstimator::reset()
{
  direction_ = OutpostDirection::unknown;
  samples_.clear();
}

OutpostDirection OutpostDirectionEstimator::direction() const { return direction_; }
}  // namespace auto_aim
