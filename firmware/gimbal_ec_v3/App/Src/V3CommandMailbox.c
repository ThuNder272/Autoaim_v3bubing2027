#include "V3CommandMailbox.h"

#ifdef V3_MAILBOX_CRITICAL_HEADER
#include V3_MAILBOX_CRITICAL_HEADER
#else
#include "FreeRTOS.h"
#include "task.h"
#define V3_MAILBOX_ENTER_CRITICAL() taskENTER_CRITICAL()
#define V3_MAILBOX_EXIT_CRITICAL() taskEXIT_CRITICAL()
#define V3_MAILBOX_ASSERT(condition) configASSERT(condition)
#endif

void v3_command_mailbox_init(v3_command_mailbox_t *box, uint16_t pose_epoch)
{
  const v3_command_snapshot_t empty = {0};
  if (box == NULL) {
    return;
  }
  box->slots[0] = empty;
  box->slots[1] = empty;
  box->pose_epoch = pose_epoch;
  box->active_index = 0u;
  box->has_snapshot = false;
  box->publisher_active = false;
  box->epoch_mismatch = false;
}

bool v3_command_mailbox_publish(
  v3_command_mailbox_t *box, const gimbal_v3_frame_t *frame, uint32_t received_at_us)
{
  uint8_t wire[GIMBAL_V3_REFERENCE_FRAME_SIZE];
  size_t index;
  uint8_t inactive_index;
  v3_command_snapshot_t *candidate;
  gimbal_v3_envelope_t envelope;
  bool accepted = false;

  if (box == NULL || frame == NULL) {
    return false;
  }

  V3_MAILBOX_ENTER_CRITICAL();
  if (box->publisher_active) {
    V3_MAILBOX_ASSERT(false);
    V3_MAILBOX_EXIT_CRITICAL();
    return false;
  }
  box->publisher_active = true;
  V3_MAILBOX_EXIT_CRITICAL();

  for (index = 0u; index < GIMBAL_V3_REFERENCE_FRAME_SIZE; ++index) {
    wire[index] = frame->bytes[index];
  }
  if (!gimbal_v3_decode_envelope(wire, sizeof(wire), &envelope) ||
      envelope.message_type != GIMBAL_V3_MSG_REFERENCE ||
      envelope.payload_length != GIMBAL_V3_REFERENCE_PAYLOAD_SIZE) {
    goto release_publisher;
  }

  inactive_index = (uint8_t)(box->active_index ^ 1u);
  candidate = &box->slots[inactive_index];
  if (!gimbal_v3_decode_reference(
        wire, sizeof(wire), &candidate->reference)) {
    goto release_publisher;
  }
  candidate->sequence = envelope.sequence;
  candidate->sender_time_us = envelope.sender_time_us;
  candidate->received_at_us = received_at_us;

  V3_MAILBOX_ENTER_CRITICAL();
  if (candidate->reference.pose_epoch != box->pose_epoch) {
    box->epoch_mismatch = true;
  }
  if (candidate->reference.pose_epoch == box->pose_epoch &&
      (!box->has_snapshot ||
       gimbal_v3_sequence_is_newer(candidate->sequence,
                                   box->slots[box->active_index].sequence))) {
    box->active_index = inactive_index;
    box->has_snapshot = true;
    box->epoch_mismatch = false;
    accepted = true;
  }
  box->publisher_active = false;
  V3_MAILBOX_EXIT_CRITICAL();
  return accepted;

release_publisher:
  V3_MAILBOX_ENTER_CRITICAL();
  box->publisher_active = false;
  V3_MAILBOX_EXIT_CRITICAL();
  return false;
}

bool v3_command_mailbox_snapshot(
  const v3_command_mailbox_t *box, v3_command_snapshot_t *out)
{
  bool available;
  if (box == NULL || out == NULL) {
    return false;
  }

  V3_MAILBOX_ENTER_CRITICAL();
  available = box->has_snapshot;
  if (available) {
    *out = box->slots[box->active_index];
  }
  V3_MAILBOX_EXIT_CRITICAL();
  return available;
}

void v3_command_mailbox_set_epoch(v3_command_mailbox_t *box, uint16_t pose_epoch)
{
  if (box == NULL) {
    return;
  }

  V3_MAILBOX_ENTER_CRITICAL();
  if (box->pose_epoch != pose_epoch) {
    box->pose_epoch = pose_epoch;
    box->has_snapshot = false;
    box->epoch_mismatch = false;
  }
  V3_MAILBOX_EXIT_CRITICAL();
}

bool v3_command_mailbox_epoch_mismatch(const v3_command_mailbox_t *box)
{
  bool mismatch;
  if (box == NULL) return false;
  V3_MAILBOX_ENTER_CRITICAL();
  mismatch = box->epoch_mismatch;
  V3_MAILBOX_EXIT_CRITICAL();
  return mismatch;
}
