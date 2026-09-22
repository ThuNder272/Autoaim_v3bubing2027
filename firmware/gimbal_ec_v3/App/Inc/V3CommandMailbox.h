#ifndef V3_COMMAND_MAILBOX_H
#define V3_COMMAND_MAILBOX_H

#include <stdbool.h>
#include <stdint.h>

#include "gimbal_v3_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  gimbal_v3_reference_t reference;
  uint16_t sequence;
  uint32_t sender_time_us;
  uint32_t received_at_us;
} v3_command_snapshot_t;

typedef struct {
  v3_command_snapshot_t slots[2];
  uint16_t pose_epoch;
  volatile uint8_t active_index;
  volatile bool has_snapshot;
} v3_command_mailbox_t;

void v3_command_mailbox_init(v3_command_mailbox_t *box, uint16_t pose_epoch);
bool v3_command_mailbox_publish(
  v3_command_mailbox_t *box, const gimbal_v3_frame_t *frame, uint32_t received_at_us);
bool v3_command_mailbox_snapshot(
  const v3_command_mailbox_t *box, v3_command_snapshot_t *out);
void v3_command_mailbox_set_epoch(v3_command_mailbox_t *box, uint16_t pose_epoch);

#ifdef __cplusplus
}
#endif

#endif
