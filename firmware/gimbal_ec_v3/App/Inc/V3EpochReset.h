#ifndef V3_EPOCH_RESET_H
#define V3_EPOCH_RESET_H
#include "V3AimControl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Deliberate local service operation, called only by the Gimbal task with a
 * fresh sensor snapshot. No UART command invokes it. A successful reset
 * invalidates the mailbox and controller history, and returns a no-target
 * hold reference to use until a fresh command arrives in the new epoch.
 * The caller must serialize world/controller access and publish the resulting
 * hold output in the same task iteration before consuming another command. */
bool v3_epoch_reset_apply(
  v3_aim_world_t *world, v3_aim_control_t *controller,
  v3_command_mailbox_t *mailbox, const v3_sensor_snapshot_t *sensor,
  v3_reference_input_t *hold_reference);

#ifdef __cplusplus
}
#endif
#endif
