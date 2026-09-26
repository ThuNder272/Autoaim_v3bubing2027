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
  volatile bool publisher_active;
  volatile bool epoch_mismatch;
} v3_command_mailbox_t;

void v3_command_mailbox_init(v3_command_mailbox_t *box, uint16_t pose_epoch);

/*
 * Single-publisher task-context contract:
 * - Exactly one designated RX task may call publish; it is not ISR-safe or
 *   reentrant. An overlapping call triggers the platform assertion and fails.
 * - The caller retains ownership of frame and must keep its first
 *   GIMBAL_V3_REFERENCE_FRAME_SIZE bytes immutable until publish returns.
 * - Frame metadata fields are untrusted and ignored. The copied wire bytes are
 *   the sole authority for type, payload length, sequence, sender time, flags,
 *   epoch, and CRC.
 * Snapshot readers may run concurrently with the publisher.
 */
bool v3_command_mailbox_publish(
  v3_command_mailbox_t *box, const gimbal_v3_frame_t *frame, uint32_t received_at_us);
bool v3_command_mailbox_snapshot(
  const v3_command_mailbox_t *box, v3_command_snapshot_t *out);
void v3_command_mailbox_set_epoch(v3_command_mailbox_t *box, uint16_t pose_epoch);
bool v3_command_mailbox_epoch_mismatch(const v3_command_mailbox_t *box);

#ifdef __cplusplus
}
#endif

#endif
