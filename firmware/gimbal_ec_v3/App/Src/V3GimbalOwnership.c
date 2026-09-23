#include "V3GimbalOwnership.h"

v3_gimbal_owner_t v3_gimbal_select_owner(
  bool gimbal_power_enabled,
  uint8_t rc_gimbal_mode,
  bool v3_control_enabled)
{
  if (!gimbal_power_enabled || rc_gimbal_mode == 0u) {
    return V3_GIMBAL_OWNER_STOP;
  }
  if (rc_gimbal_mode == 1u) {
    return V3_GIMBAL_OWNER_MANUAL;
  }
  if (rc_gimbal_mode == 2u && v3_control_enabled) {
    return V3_GIMBAL_OWNER_V3_AUTO;
  }
  return V3_GIMBAL_OWNER_STOP;
}
