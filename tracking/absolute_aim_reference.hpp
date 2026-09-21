#ifndef SF2_CPP__TRACKING__ABSOLUTE_AIM_REFERENCE_HPP
#define SF2_CPP__TRACKING__ABSOLUTE_AIM_REFERENCE_HPP

#include <cstdint>

#include "protocol/gimbal_v3.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace sf2
{
namespace tracking
{

protocol::GimbalReference make_angle_only_reference(
  const auto_aim::AimPoint & point, std::uint16_t pose_epoch,
  std::uint32_t reference_time_ec_us, bool fire_request);

}  // namespace tracking
}  // namespace sf2

#endif  // SF2_CPP__TRACKING__ABSOLUTE_AIM_REFERENCE_HPP
