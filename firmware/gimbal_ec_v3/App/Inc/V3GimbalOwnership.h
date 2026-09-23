#ifndef V3_GIMBAL_OWNERSHIP_H
#define V3_GIMBAL_OWNERSHIP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  V3_GIMBAL_OWNER_STOP = 0,
  V3_GIMBAL_OWNER_MANUAL,
  V3_GIMBAL_OWNER_V3_AUTO
} v3_gimbal_owner_t;

v3_gimbal_owner_t v3_gimbal_select_owner(
  bool gimbal_power_enabled,
  uint8_t rc_gimbal_mode,
  bool v3_control_enabled);

#ifdef __cplusplus
}
#endif

#endif
