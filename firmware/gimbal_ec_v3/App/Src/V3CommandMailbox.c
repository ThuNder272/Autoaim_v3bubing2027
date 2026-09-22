#include "V3CommandMailbox.h"

#ifdef V3_MAILBOX_CRITICAL_HEADER
#include V3_MAILBOX_CRITICAL_HEADER
#else
#include "FreeRTOS.h"
#include "task.h"
#define V3_MAILBOX_ENTER_CRITICAL() taskENTER_CRITICAL()
#define V3_MAILBOX_EXIT_CRITICAL() taskEXIT_CRITICAL()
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
}

bool v3_command_mailbox_publish(
  v3_command_mailbox_t *box, const gimbal_v3_frame_t *frame, uint32_t received_at_us)
{
  uint8_t inactive_index;
  v3_command_snapshot_t *candidate;
  bool accepted = false;

  if (box == NULL || frame == NULL ||
      frame->message_type != GIMBAL_V3_MSG_REFERENCE ||
      frame->payload_length != GIMBAL_V3_REFERENCE_PAYLOAD_SIZE ||
      frame->size != GIMBAL_V3_REFERENCE_FRAME_SIZE) {
    return false;
  }

  inactive_index = (uint8_t)(box->active_index ^ 1u);
  candidate = &box->slots[inactive_index];
  if (!gimbal_v3_decode_reference(
        frame->bytes, frame->size, &candidate->reference)) {
    return false;
  }
  candidate->sequence = frame->sequence;
  candidate->sender_time_us = frame->sender_time_us;
  candidate->received_at_us = received_at_us;

  V3_MAILBOX_ENTER_CRITICAL();
  if (candidate->reference.pose_epoch == box->pose_epoch &&
      (!box->has_snapshot ||
       gimbal_v3_sequence_is_newer(candidate->sequence,
                                   box->slots[box->active_index].sequence))) {
    box->active_index = inactive_index;
    box->has_snapshot = true;
    accepted = true;
  }
  V3_MAILBOX_EXIT_CRITICAL();
  return accepted;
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
  box->pose_epoch = pose_epoch;
  box->has_snapshot = false;
  V3_MAILBOX_EXIT_CRITICAL();
}
