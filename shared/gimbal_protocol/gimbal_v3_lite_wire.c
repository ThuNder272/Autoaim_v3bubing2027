#include "gimbal_v3_lite_wire.h"

#include <limits.h>
#include <string.h>

static void write_u16_le(uint8_t *dst, uint16_t value)
{
  dst[0] = (uint8_t)value;
  dst[1] = (uint8_t)(value >> 8);
}

static void write_u32_le(uint8_t *dst, uint32_t value)
{
  dst[0] = (uint8_t)value;
  dst[1] = (uint8_t)(value >> 8);
  dst[2] = (uint8_t)(value >> 16);
  dst[3] = (uint8_t)(value >> 24);
}

static uint16_t read_u16_le(const uint8_t *src)
{
  return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static uint32_t read_u32_le(const uint8_t *src)
{
  return (uint32_t)src[0] |
         ((uint32_t)src[1] << 8) |
         ((uint32_t)src[2] << 16) |
         ((uint32_t)src[3] << 24);
}

static int16_t read_i16_le(const uint8_t *src)
{
  const uint16_t value = read_u16_le(src);
  if (value <= INT16_MAX) {
    return (int16_t)value;
  }
  return (int16_t)(-1 - (int16_t)(UINT16_MAX - value));
}

static bool command_is_valid(const gimbal_v3_lite_command_t *value)
{
  const uint8_t required_fire_flags =
    GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE |
    GIMBAL_V3_LITE_FLAG_TARGET_VALID;
  return value != NULL &&
         (value->flags & (uint8_t)~GIMBAL_V3_LITE_COMMAND_FLAGS_MASK) == 0u &&
         value->pose_epoch != 0u &&
         value->aim_yaw_cdeg >= -18000 &&
         value->aim_yaw_cdeg < 18000 &&
         value->aim_pitch_cdeg >= -18000 &&
         value->aim_pitch_cdeg <= 18000 &&
         ((value->flags & GIMBAL_V3_LITE_FLAG_FIRE_REQUEST) == 0u ||
          (value->flags & required_fire_flags) == required_fire_flags) &&
         ((value->flags & GIMBAL_V3_LITE_FLAG_TARGET_VALID) == 0u ||
          (value->flags & GIMBAL_V3_LITE_FLAG_REFERENCE_TIME_VALID) != 0u);
}

uint16_t gimbal_v3_lite_crc16_ccitt_false(const uint8_t *bytes, size_t size)
{
  uint16_t crc = 0xFFFFu;
  size_t index;
  if (bytes == NULL && size != 0u) {
    return 0u;
  }
  for (index = 0u; index < size; ++index) {
    unsigned bit;
    crc ^= (uint16_t)bytes[index] << 8;
    for (bit = 0u; bit < 8u; ++bit) {
      crc = (crc & 0x8000u) != 0u ?
        (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

bool gimbal_v3_lite_sequence_is_newer(uint16_t candidate, uint16_t previous)
{
  return (int16_t)(candidate - previous) > 0;
}

size_t gimbal_v3_lite_frame_size_for_type(uint8_t message_type)
{
  switch (message_type) {
    case GIMBAL_V3_LITE_MSG_COMMAND:
      return GIMBAL_V3_LITE_COMMAND_FRAME_SIZE;
    case GIMBAL_V3_LITE_MSG_SYNC_REQUEST:
      return GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE;
    case GIMBAL_V3_LITE_MSG_POSE:
      return GIMBAL_V3_LITE_POSE_FRAME_SIZE;
    case GIMBAL_V3_LITE_MSG_SYNC_RESPONSE:
      return GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE;
    default:
      return 0u;
  }
}

static bool validate_frame(
  const uint8_t *frame, size_t size, uint8_t type, size_t required_size)
{
  return frame != NULL &&
         size == required_size &&
         frame[0] == GIMBAL_V3_LITE_SOF0 &&
         frame[1] == GIMBAL_V3_LITE_SOF1 &&
         frame[2] == type &&
         read_u16_le(frame + size - 2u) ==
           gimbal_v3_lite_crc16_ccitt_false(frame + 2u, size - 4u);
}

static size_t begin_frame(
  uint8_t *out, size_t capacity, uint8_t type, size_t size)
{
  size_t index;
  if (out == NULL || capacity < size) {
    return 0u;
  }
  for (index = 0u; index < size; ++index) {
    out[index] = 0u;
  }
  out[0] = GIMBAL_V3_LITE_SOF0;
  out[1] = GIMBAL_V3_LITE_SOF1;
  out[2] = type;
  return size;
}

static size_t finish_frame(uint8_t *out, size_t size)
{
  const uint16_t crc =
    gimbal_v3_lite_crc16_ccitt_false(out + 2u, size - 4u);
  write_u16_le(out + size - 2u, crc);
  return size;
}

void gimbal_v3_lite_parser_init(gimbal_v3_lite_parser_t *parser)
{
  if (parser == NULL) {
    return;
  }
  parser->size = 0u;
  parser->expected_size = 0u;
  parser->frames_ok = 0u;
  parser->crc_errors = 0u;
  parser->type_errors = 0u;
}

static void parser_restart(gimbal_v3_lite_parser_t *parser, uint8_t byte)
{
  parser->size = byte == GIMBAL_V3_LITE_SOF0 ? 1u : 0u;
  parser->expected_size = 0u;
  if (parser->size == 1u) {
    parser->buffer[0] = byte;
  }
}

static void parser_resync_buffer(gimbal_v3_lite_parser_t *parser)
{
  size_t index;
  parser->expected_size = 0u;

  for (index = 0u; index + 1u < parser->size; ++index) {
    if (parser->buffer[index] == GIMBAL_V3_LITE_SOF0 &&
        parser->buffer[index + 1u] == GIMBAL_V3_LITE_SOF1)
    {
      if (index != 0u) {
        memmove(parser->buffer, parser->buffer + index, parser->size - index);
        parser->size -= index;
      }
      return;
    }
  }
  if (parser->size != 0u &&
      parser->buffer[parser->size - 1u] == GIMBAL_V3_LITE_SOF0)
  {
    parser->buffer[0] = GIMBAL_V3_LITE_SOF0;
    parser->size = 1u;
  } else {
    parser->size = 0u;
  }
}

static void parser_drop_header_and_resync(gimbal_v3_lite_parser_t *parser)
{
  if (parser->size <= 2u) {
    parser->size = 0u;
    parser->expected_size = 0u;
    return;
  }
  memmove(parser->buffer, parser->buffer + 2u, parser->size - 2u);
  parser->size -= 2u;
  parser_resync_buffer(parser);
}

bool gimbal_v3_lite_parser_feed_byte(
  gimbal_v3_lite_parser_t *parser, uint8_t byte, gimbal_v3_lite_frame_t *out)
{
  if (parser == NULL) {
    return false;
  }
  if (parser->size == 0u) {
    parser_restart(parser, byte);
    return false;
  }
  if (parser->size == 1u) {
    if (byte == GIMBAL_V3_LITE_SOF1) {
      parser->buffer[1] = byte;
      parser->size = 2u;
    } else {
      parser_restart(parser, byte);
    }
    return false;
  }

  parser->buffer[parser->size++] = byte;
  for (;;) {
    if (parser->size < 3u) {
      return false;
    }
    if (parser->expected_size == 0u) {
      parser->expected_size =
        gimbal_v3_lite_frame_size_for_type(parser->buffer[2]);
    }
    if (parser->expected_size == 0u) {
      ++parser->type_errors;
      parser_drop_header_and_resync(parser);
      continue;
    }
    if (parser->size < parser->expected_size) {
      return false;
    }
    if (!validate_frame(
        parser->buffer, parser->expected_size, parser->buffer[2],
        parser->expected_size))
    {
      ++parser->crc_errors;
      parser_drop_header_and_resync(parser);
      continue;
    }

    {
      const size_t consumed_size = parser->expected_size;
      if (out != NULL) {
        size_t index;
        for (index = 0u; index < consumed_size; ++index) {
          out->bytes[index] = parser->buffer[index];
        }
        out->size = consumed_size;
        out->message_type = parser->buffer[2];
      }
      ++parser->frames_ok;
      if (parser->size > consumed_size) {
        memmove(
          parser->buffer, parser->buffer + consumed_size,
          parser->size - consumed_size);
        parser->size -= consumed_size;
      } else {
        parser->size = 0u;
      }
      parser_resync_buffer(parser);
      return out != NULL;
    }
  }
}

size_t gimbal_v3_lite_encode_command(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_command_t *value)
{
  if (!command_is_valid(value) ||
      begin_frame(out, capacity, GIMBAL_V3_LITE_MSG_COMMAND,
                  GIMBAL_V3_LITE_COMMAND_FRAME_SIZE) == 0u)
  {
    return 0u;
  }
  out[3] = value->flags;
  write_u16_le(out + 4u, value->command_sequence);
  out[6] = value->pose_epoch;
  out[7] = 0u;
  write_u32_le(out + 8u, value->reference_time_ec_us);
  write_u16_le(out + 12u, (uint16_t)value->aim_yaw_cdeg);
  write_u16_le(out + 14u, (uint16_t)value->aim_pitch_cdeg);
  return finish_frame(out, GIMBAL_V3_LITE_COMMAND_FRAME_SIZE);
}

bool gimbal_v3_lite_decode_command(
  const uint8_t *frame, size_t size, gimbal_v3_lite_command_t *out)
{
  gimbal_v3_lite_command_t decoded;
  if (out == NULL ||
      !validate_frame(frame, size, GIMBAL_V3_LITE_MSG_COMMAND,
                      GIMBAL_V3_LITE_COMMAND_FRAME_SIZE)) {
    return false;
  }
  if (frame[7] != 0u) {
    return false;
  }
  decoded.flags = frame[3];
  decoded.command_sequence = read_u16_le(frame + 4u);
  decoded.pose_epoch = frame[6];
  decoded.reference_time_ec_us = read_u32_le(frame + 8u);
  decoded.aim_yaw_cdeg = read_i16_le(frame + 12u);
  decoded.aim_pitch_cdeg = read_i16_le(frame + 14u);
  if (!command_is_valid(&decoded)) {
    return false;
  }
  *out = decoded;
  return true;
}

size_t gimbal_v3_lite_encode_pose(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_pose_t *value)
{
  if (value == NULL ||
      value->control_mode > GIMBAL_V3_LITE_MODE_SCAN ||
      begin_frame(out, capacity, GIMBAL_V3_LITE_MSG_POSE,
                  GIMBAL_V3_LITE_POSE_FRAME_SIZE) == 0u)
  {
    return 0u;
  }
  out[3] = value->control_mode;
  out[4] = value->status_flags;
  out[5] = value->pose_epoch;
  write_u16_le(out + 6u, value->ack_command_sequence);
  write_u32_le(out + 8u, value->sample_time_ec_us);
  write_u16_le(out + 12u, (uint16_t)value->qw_q14);
  write_u16_le(out + 14u, (uint16_t)value->qx_q14);
  write_u16_le(out + 16u, (uint16_t)value->qy_q14);
  write_u16_le(out + 18u, (uint16_t)value->qz_q14);
  write_u16_le(out + 20u, value->command_age_ms);
  return finish_frame(out, GIMBAL_V3_LITE_POSE_FRAME_SIZE);
}

bool gimbal_v3_lite_decode_pose(
  const uint8_t *frame, size_t size, gimbal_v3_lite_pose_t *out)
{
  if (out == NULL ||
      !validate_frame(frame, size, GIMBAL_V3_LITE_MSG_POSE,
                      GIMBAL_V3_LITE_POSE_FRAME_SIZE) ||
      frame[3] > GIMBAL_V3_LITE_MODE_SCAN)
  {
    return false;
  }
  out->control_mode = frame[3];
  out->status_flags = frame[4];
  out->pose_epoch = frame[5];
  out->ack_command_sequence = read_u16_le(frame + 6u);
  out->sample_time_ec_us = read_u32_le(frame + 8u);
  out->qw_q14 = read_i16_le(frame + 12u);
  out->qx_q14 = read_i16_le(frame + 14u);
  out->qy_q14 = read_i16_le(frame + 16u);
  out->qz_q14 = read_i16_le(frame + 18u);
  out->command_age_ms = read_u16_le(frame + 20u);
  return true;
}

size_t gimbal_v3_lite_encode_sync_request(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_sync_request_t *value)
{
  if (value == NULL ||
      begin_frame(out, capacity, GIMBAL_V3_LITE_MSG_SYNC_REQUEST,
                  GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE) == 0u)
  {
    return 0u;
  }
  out[3] = value->sync_id;
  write_u32_le(out + 4u, value->t1_vision_us);
  return finish_frame(out, GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE);
}

bool gimbal_v3_lite_decode_sync_request(
  const uint8_t *frame, size_t size, gimbal_v3_lite_sync_request_t *out)
{
  if (out == NULL ||
      !validate_frame(frame, size, GIMBAL_V3_LITE_MSG_SYNC_REQUEST,
                      GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE))
  {
    return false;
  }
  out->sync_id = frame[3];
  out->t1_vision_us = read_u32_le(frame + 4u);
  return true;
}

size_t gimbal_v3_lite_encode_sync_response(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_sync_response_t *value)
{
  if (value == NULL ||
      begin_frame(out, capacity, GIMBAL_V3_LITE_MSG_SYNC_RESPONSE,
                  GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE) == 0u)
  {
    return 0u;
  }
  out[3] = value->sync_id;
  write_u32_le(out + 4u, value->t1_vision_us);
  write_u32_le(out + 8u, value->t2_ec_receive_us);
  write_u32_le(out + 12u, value->t3_ec_send_us);
  return finish_frame(out, GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE);
}

bool gimbal_v3_lite_decode_sync_response(
  const uint8_t *frame, size_t size, gimbal_v3_lite_sync_response_t *out)
{
  if (out == NULL ||
      !validate_frame(frame, size, GIMBAL_V3_LITE_MSG_SYNC_RESPONSE,
                      GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE))
  {
    return false;
  }
  out->sync_id = frame[3];
  out->t1_vision_us = read_u32_le(frame + 4u);
  out->t2_ec_receive_us = read_u32_le(frame + 8u);
  out->t3_ec_send_us = read_u32_le(frame + 12u);
  return true;
}
