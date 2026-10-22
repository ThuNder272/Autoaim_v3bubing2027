#ifndef SF2_CPP__TRACKING__ABSOLUTE_AIM_REFERENCE_HPP
#define SF2_CPP__TRACKING__ABSOLUTE_AIM_REFERENCE_HPP

#include <cstdint>
#include <chrono>

#include "protocol/aim_world_types.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace sf2
{
namespace tracking
{

protocol::GimbalReference make_angle_only_reference(
  const auto_aim::AimPoint & point, std::uint16_t pose_epoch,
  std::uint32_t reference_time_ec_us, bool fire_request);

enum class DerivativeReason
{
  none,
  disabled,
  invalid_ballistic,
  invalid_time,
  time_sync_lost,
  rate_limit,
  acceleration_limit,
};

struct AngularDerivativeConfig
{
  double max_rate_rad_s = 0.0;
  double max_acceleration_rad_s2 = 0.0;
  double filter_cutoff_hz = 0.0;
};

struct TrajectoryReferenceContext
{
  std::uint16_t pose_epoch = 0;
  std::uint32_t reference_time_ec_us = 0;
  std::chrono::steady_clock::time_point frame_time {};
  int target_id = -1;
  bool time_sync_valid = false;
  bool enable_velocity = false;
  bool enable_acceleration = false;
  bool fire_request = false;
};

class AngularDerivativeFilter
{
public:
  explicit AngularDerivativeFilter(AngularDerivativeConfig config);
  protocol::GimbalReference make_reference(
    const auto_aim::AimTrajectory & trajectory, const TrajectoryReferenceContext & context);
  void reset();
  DerivativeReason velocity_reason() const { return velocity_reason_; }
  DerivativeReason acceleration_reason() const { return acceleration_reason_; }

private:
  AngularDerivativeConfig config_;
  bool initialized_ = false;
  bool acceleration_initialized_ = false;
  std::chrono::steady_clock::time_point previous_time_ {};
  int previous_target_id_ = -1;
  std::uint16_t previous_epoch_ = 0;
  double yaw_rate_ = 0.0;
  double pitch_rate_ = 0.0;
  double yaw_acceleration_ = 0.0;
  double pitch_acceleration_ = 0.0;
  DerivativeReason velocity_reason_ = DerivativeReason::none;
  DerivativeReason acceleration_reason_ = DerivativeReason::none;
};

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__ABSOLUTE_AIM_REFERENCE_HPP
