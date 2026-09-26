#include "V3EpochReset.h"

bool v3_epoch_reset_apply(
  v3_aim_world_t *world, v3_aim_control_t *controller,
  v3_command_mailbox_t *mailbox, const v3_sensor_snapshot_t *sensor,
  v3_reference_input_t *hold_reference)
{
  v3_aim_world_t candidate;
  const v3_reference_input_t empty = {0};
  if (world == NULL || controller == NULL || mailbox == NULL ||
      sensor == NULL || hold_reference == NULL) {
    return false;
  }
  candidate = *world;
  if (!v3_aim_world_rezero(
        &candidate, sensor->q_earth_from_sensor, sensor->sample_time_us)) {
    return false;
  }
  /* Publish mailbox rejection before making the new basis visible. A racing
   * RX publisher validates the epoch again inside its commit critical section. */
  v3_command_mailbox_set_epoch(mailbox, candidate.snapshot.pose_epoch);
  *world = candidate;
  v3_aim_control_init(controller);
  *hold_reference = empty;
  hold_reference->available = true;
  hold_reference->control_enable = true;
  hold_reference->pose_epoch = candidate.snapshot.pose_epoch;
  hold_reference->received_at_us = sensor->sample_time_us;
  return true;
}
