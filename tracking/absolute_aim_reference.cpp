#include "tracking/absolute_aim_reference.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "tools/math_tools.hpp"

namespace sf2
{
namespace tracking
{

protocol::GimbalReference make_angle_only_reference(
  const auto_aim::AimPoint & point, std::uint16_t pose_epoch,
  std::uint32_t reference_time_ec_us, bool fire_request)
{
  protocol::GimbalReference reference;
  reference.pose_epoch = pose_epoch;
  reference.control_enable = true;
  reference.target_valid = point.valid;
  reference.fire_request = fire_request;
  reference.velocity_valid = false;
  reference.acceleration_valid = false;
  reference.time_sync_valid = true;
  reference.reference_time_ec_us = reference_time_ec_us;
  reference.yaw_rad = tools::limit_rad(point.yaw);
  reference.pitch_down_rad = -point.pitch;
  reference.yaw_rate_rad_s = 0.0;
  reference.pitch_down_rate_rad_s = 0.0;
  reference.yaw_acceleration_rad_s2 = 0.0;
  reference.pitch_down_acceleration_rad_s2 = 0.0;
  return reference;
}

AngularDerivativeFilter::AngularDerivativeFilter(AngularDerivativeConfig config)
: config_(config)
{
}

void AngularDerivativeFilter::reset()
{
  initialized_ = false;
  acceleration_initialized_ = false;
  yaw_rate_ = pitch_rate_ = yaw_acceleration_ = pitch_acceleration_ = 0.0;
}

protocol::GimbalReference AngularDerivativeFilter::make_reference(
  const auto_aim::AimTrajectory & trajectory, const TrajectoryReferenceContext & context)
{
  const auto valid_sample = [](const auto_aim::AimPoint & sample) {
    return sample.valid && std::isfinite(sample.yaw) && std::isfinite(sample.pitch);
  };
  const auto current = valid_sample(trajectory.samples[0]) ?
    trajectory.samples[0] : auto_aim::AimPoint{};
  auto reference = make_angle_only_reference(
    current, context.pose_epoch, context.reference_time_ec_us,
    context.fire_request);
  reference.time_sync_valid = context.time_sync_valid;
  velocity_reason_ = DerivativeReason::none;
  acceleration_reason_ = DerivativeReason::none;

  if (!context.time_sync_valid) {
    reset();
    velocity_reason_ = acceleration_reason_ = DerivativeReason::time_sync_lost;
    reference.fire_request = false;
    return reference;
  }
  if (!std::all_of(trajectory.samples.begin(), trajectory.samples.end(), valid_sample)) {
    reset();
    velocity_reason_ = acceleration_reason_ = DerivativeReason::invalid_ballistic;
    reference.fire_request = false;
    return reference;
  }

  double dt = 0.0;
  if (initialized_) {
    dt = std::chrono::duration<double>(context.frame_time - previous_time_).count();
    if (dt <= 0.0) {
      reset();
      velocity_reason_ = acceleration_reason_ = DerivativeReason::invalid_time;
      reference.fire_request = false;
      return reference;
    }
    if (dt > 0.050 || context.target_id != previous_target_id_ ||
        context.pose_epoch != previous_epoch_) {
      reset();
    }
  }

  constexpr double h = auto_aim::AimTrajectory::kStepS;
  const double y0 = trajectory.samples[0].yaw;
  const double y1 = y0 + tools::limit_rad(trajectory.samples[1].yaw - y0);
  const double y2 = y1 + tools::limit_rad(trajectory.samples[2].yaw - trajectory.samples[1].yaw);
  const double p0 = -trajectory.samples[0].pitch;
  const double p1 = -trajectory.samples[1].pitch;
  const double p2 = -trajectory.samples[2].pitch;
  const double yaw_rate = (-3.0 * y0 + 4.0 * y1 - y2) / (2.0 * h);
  const double pitch_rate = (-3.0 * p0 + 4.0 * p1 - p2) / (2.0 * h);
  const double yaw_acceleration = (y0 - 2.0 * y1 + y2) / (h * h);
  const double pitch_acceleration = (p0 - 2.0 * p1 + p2) / (h * h);
  if (!std::isfinite(yaw_rate) || !std::isfinite(pitch_rate) ||
      !std::isfinite(yaw_acceleration) || !std::isfinite(pitch_acceleration)) {
    reset();
    velocity_reason_ = acceleration_reason_ = DerivativeReason::invalid_ballistic;
    reference.fire_request = false;
    return reference;
  }

  const double max_rate = std::max(0.0, config_.max_rate_rad_s);
  const double max_acceleration = std::max(0.0, config_.max_acceleration_rad_s2);
  const bool rate_clamped = max_rate <= 0.0 ||
    std::abs(yaw_rate) > max_rate || std::abs(pitch_rate) > max_rate;
  const bool acceleration_clamped = max_acceleration <= 0.0 ||
    std::abs(yaw_acceleration) > max_acceleration ||
    std::abs(pitch_acceleration) > max_acceleration;
  if (rate_clamped) {
    reset();
    velocity_reason_ = acceleration_reason_ = DerivativeReason::rate_limit;
    reference.yaw_rate_rad_s = std::clamp(yaw_rate, -max_rate, max_rate);
    reference.pitch_down_rate_rad_s = std::clamp(pitch_rate, -max_rate, max_rate);
    reference.yaw_acceleration_rad_s2 = std::clamp(
      yaw_acceleration, -max_acceleration, max_acceleration);
    reference.pitch_down_acceleration_rad_s2 = std::clamp(
      pitch_acceleration, -max_acceleration, max_acceleration);
    reference.velocity_valid = false;
    if (!context.enable_velocity) {
      reference.yaw_rate_rad_s = 0.0;
      reference.pitch_down_rate_rad_s = 0.0;
    }
    if (!context.enable_acceleration || !reference.velocity_valid) {
      reference.yaw_acceleration_rad_s2 = 0.0;
      reference.pitch_down_acceleration_rad_s2 = 0.0;
    }
    reference.fire_request = false;
    return reference;
  }

  const double alpha = initialized_ && config_.filter_cutoff_hz > 0.0
    ? 1.0 - std::exp(-2.0 * std::numbers::pi * config_.filter_cutoff_hz * dt)
    : 1.0;
  yaw_rate_ += alpha * (yaw_rate - yaw_rate_);
  pitch_rate_ += alpha * (pitch_rate - pitch_rate_);
  initialized_ = true;
  previous_time_ = context.frame_time;
  previous_target_id_ = context.target_id;
  previous_epoch_ = context.pose_epoch;

  if (acceleration_clamped) {
    acceleration_initialized_ = false;
    yaw_acceleration_ = pitch_acceleration_ = 0.0;
    reference.yaw_rate_rad_s = std::clamp(yaw_rate_, -max_rate, max_rate);
    reference.pitch_down_rate_rad_s = std::clamp(pitch_rate_, -max_rate, max_rate);
    reference.yaw_acceleration_rad_s2 = std::clamp(
      yaw_acceleration, -max_acceleration, max_acceleration);
    reference.pitch_down_acceleration_rad_s2 = std::clamp(
      pitch_acceleration, -max_acceleration, max_acceleration);
    reference.velocity_valid = context.enable_velocity;
    velocity_reason_ = context.enable_velocity ? DerivativeReason::none : DerivativeReason::disabled;
    acceleration_reason_ = DerivativeReason::acceleration_limit;
    if (!context.enable_velocity) {
      reference.yaw_rate_rad_s = reference.pitch_down_rate_rad_s = 0.0;
    }
    if (!context.enable_acceleration || !reference.velocity_valid) {
      reference.yaw_acceleration_rad_s2 =
        reference.pitch_down_acceleration_rad_s2 = 0.0;
    }
    reference.fire_request = false;
    return reference;
  }

  const double acceleration_alpha = acceleration_initialized_ ? alpha : 1.0;
  yaw_acceleration_ += acceleration_alpha * (yaw_acceleration - yaw_acceleration_);
  pitch_acceleration_ += acceleration_alpha * (pitch_acceleration - pitch_acceleration_);
  acceleration_initialized_ = true;

  reference.yaw_rate_rad_s = std::clamp(yaw_rate_, -max_rate, max_rate);
  reference.pitch_down_rate_rad_s = std::clamp(pitch_rate_, -max_rate, max_rate);
  reference.yaw_acceleration_rad_s2 = std::clamp(
    yaw_acceleration_, -max_acceleration, max_acceleration);
  reference.pitch_down_acceleration_rad_s2 = std::clamp(
    pitch_acceleration_, -max_acceleration, max_acceleration);
  reference.velocity_valid = context.enable_velocity;
  reference.acceleration_valid = context.enable_acceleration &&
    reference.velocity_valid;
  velocity_reason_ = context.enable_velocity ? DerivativeReason::none : DerivativeReason::disabled;
  acceleration_reason_ = context.enable_acceleration ? velocity_reason_ : DerivativeReason::disabled;
  if (!context.enable_velocity) {
    reference.yaw_rate_rad_s = 0.0;
    reference.pitch_down_rate_rad_s = 0.0;
  }
  if (!context.enable_acceleration || !reference.velocity_valid) {
    reference.yaw_acceleration_rad_s2 = 0.0;
    reference.pitch_down_acceleration_rad_s2 = 0.0;
  }
  return reference;
}

}  // namespace tracking
}  // namespace sf2
