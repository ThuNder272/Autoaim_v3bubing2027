#include "gimbal_v3_wire.h"

#include <limits.h>

enum {
  GIMBAL_V3_HEADER_SIZE = 12u,
  GIMBAL_V3_CRC_AND_TAIL_SIZE = 4u
};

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

static void write_i16_le(uint8_t *dst, int16_t value)
{
  write_u16_le(dst, (uint16_t)value);
}

static void write_i32_le(uint8_t *dst, int32_t value)
{
  write_u32_le(dst, (uint32_t)value);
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

static int32_t read_i32_le(const uint8_t *src)
{
  const uint32_t value = read_u32_le(src);
  if (value <= INT32_MAX) {
    return (int32_t)value;
  }
  return -1 - (int32_t)(UINT32_MAX - value);
}

static void parser_reset_retaining_trailing_sof(gimbal_v3_parser_t *parser)
{
  const bool trailing_sof = parser->size != 0u &&
                            parser->buffer[parser->size - 1u] == GIMBAL_V3_SOF0;
  parser->size = trailing_sof ? 1u : 0u;
  if (trailing_sof) {
    parser->buffer[0] = GIMBAL_V3_SOF0;
  }
}

void gimbal_v3_parser_init(gimbal_v3_parser_t *parser)
{
  if (parser == NULL) {
    return;
  }
  parser->size = 0u;
  parser->frames_ok = 0u;
  parser->length_errors = 0u;
  parser->version_errors = 0u;
  parser->crc_errors = 0u;
  parser->tail_errors = 0u;
}

bool gimbal_v3_parser_feed_byte(gimbal_v3_parser_t *parser, uint8_t byte,
                                gimbal_v3_frame_t *out)
{
  size_t frame_size;
  uint16_t payload_length;

  if (parser == NULL) {
    return false;
  }
  if (parser->size == 0u) {
    if (byte == GIMBAL_V3_SOF0) {
      parser->buffer[0] = byte;
      parser->size = 1u;
    }
    return false;
  }
  if (parser->size == 1u) {
    if (byte == GIMBAL_V3_SOF1) {
      parser->buffer[1] = byte;
      parser->size = 2u;
    } else if (byte != GIMBAL_V3_SOF0) {
      parser->size = 0u;
    }
    return false;
  }

  parser->buffer[parser->size++] = byte;
  if (parser->size == GIMBAL_V3_HEADER_SIZE) {
    payload_length = read_u16_le(parser->buffer + 4u);
    if (parser->buffer[2] != GIMBAL_V3_VERSION) {
      ++parser->version_errors;
      parser_reset_retaining_trailing_sof(parser);
      return false;
    }
    if (payload_length > GIMBAL_V3_MAX_PAYLOAD) {
      ++parser->length_errors;
      parser_reset_retaining_trailing_sof(parser);
      return false;
    }
  }

  if (parser->size < GIMBAL_V3_HEADER_SIZE) {
    return false;
  }
  payload_length = read_u16_le(parser->buffer + 4u);
  frame_size = GIMBAL_V3_FRAME_OVERHEAD + (size_t)payload_length;
  if (parser->size < frame_size) {
    return false;
  }

  if (parser->buffer[frame_size - 2u] != GIMBAL_V3_TAIL0 ||
      parser->buffer[frame_size - 1u] != GIMBAL_V3_TAIL1) {
    ++parser->tail_errors;
    parser_reset_retaining_trailing_sof(parser);
    return false;
  }
  if (read_u16_le(parser->buffer + frame_size - 4u) !=
      gimbal_v3_crc16_ccitt_false(parser->buffer + 2u, frame_size - 6u)) {
    ++parser->crc_errors;
    parser_reset_retaining_trailing_sof(parser);
    return false;
  }

  if (out != NULL) {
    size_t index;
    for (index = 0u; index < frame_size; ++index) {
      out->bytes[index] = parser->buffer[index];
    }
    out->size = frame_size;
    out->message_type = parser->buffer[3];
    out->payload_length = payload_length;
    out->sequence = read_u16_le(parser->buffer + 6u);
    out->sender_time_us = read_u32_le(parser->buffer + 8u);
  }
  ++parser->frames_ok;
  parser->size = 0u;
  return out != NULL;
}

bool gimbal_v3_sequence_is_newer(uint16_t candidate, uint16_t previous)
{
  const int16_t delta = (int16_t)(candidate - previous);
  return delta > 0;
}

uint16_t gimbal_v3_crc16_ccitt_false(const uint8_t *bytes, size_t size)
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
      crc = (crc & 0x8000u) != 0u ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

bool gimbal_v3_decode_envelope(
  const uint8_t *frame, size_t size, gimbal_v3_envelope_t *out)
{
  uint16_t payload_length;
  if (frame == NULL || out == NULL || size < GIMBAL_V3_FRAME_OVERHEAD ||
      frame[0] != GIMBAL_V3_SOF0 || frame[1] != GIMBAL_V3_SOF1 ||
      frame[2] != GIMBAL_V3_VERSION) {
    return false;
  }

  payload_length = read_u16_le(frame + 4u);
  if (payload_length > GIMBAL_V3_MAX_PAYLOAD ||
      size != GIMBAL_V3_FRAME_OVERHEAD + (size_t)payload_length ||
      frame[size - 2u] != GIMBAL_V3_TAIL0 ||
      frame[size - 1u] != GIMBAL_V3_TAIL1 ||
      read_u16_le(frame + size - 4u) !=
        gimbal_v3_crc16_ccitt_false(frame + 2u, size - 6u)) {
    return false;
  }

  out->message_type = frame[3];
  out->payload_length = payload_length;
  out->sequence = read_u16_le(frame + 6u);
  out->sender_time_us = read_u32_le(frame + 8u);
  return true;
}

static size_t begin_frame(uint8_t *out, size_t capacity, uint8_t message_type,
                          uint16_t payload_size, uint16_t sequence, uint32_t sender_time_us)
{
  const size_t frame_size = GIMBAL_V3_FRAME_OVERHEAD + (size_t)payload_size;
  if (out == NULL || capacity < frame_size) {
    return 0u;
  }
  out[0] = GIMBAL_V3_SOF0;
  out[1] = GIMBAL_V3_SOF1;
  out[2] = GIMBAL_V3_VERSION;
  out[3] = message_type;
  write_u16_le(out + 4, payload_size);
  write_u16_le(out + 6, sequence);
  write_u32_le(out + 8, sender_time_us);
  return frame_size;
}

static size_t finish_frame(uint8_t *out, size_t frame_size)
{
  const uint16_t crc = gimbal_v3_crc16_ccitt_false(out + 2, frame_size - 6u);
  write_u16_le(out + frame_size - 4u, crc);
  out[frame_size - 2u] = GIMBAL_V3_TAIL0;
  out[frame_size - 1u] = GIMBAL_V3_TAIL1;
  return frame_size;
}

static bool validate_frame(const uint8_t *frame, size_t size, uint8_t message_type,
                           uint16_t payload_size)
{
  gimbal_v3_envelope_t envelope;
  return gimbal_v3_decode_envelope(frame, size, &envelope) &&
         envelope.message_type == message_type &&
         envelope.payload_length == payload_size;
}

static bool reference_is_valid(const gimbal_v3_reference_t *value)
{
  return value != NULL && (value->flags & (uint16_t)~GIMBAL_V3_REFERENCE_FLAGS_MASK) == 0u;
}

size_t gimbal_v3_encode_reference(uint8_t *out, size_t capacity, uint16_t sequence,
                                  uint32_t sender_time_us, const gimbal_v3_reference_t *value)
{
  uint8_t *payload;
  const size_t frame_size = begin_frame(out, capacity, GIMBAL_V3_MSG_REFERENCE,
                                        GIMBAL_V3_REFERENCE_PAYLOAD_SIZE, sequence, sender_time_us);
  if (frame_size == 0u || !reference_is_valid(value)) {
    return 0u;
  }
  payload = out + GIMBAL_V3_HEADER_SIZE;
  write_u16_le(payload, value->pose_epoch);
  write_u16_le(payload + 2, value->flags);
  write_u32_le(payload + 4, value->reference_time_ec_us);
  write_i32_le(payload + 8, value->yaw_ref_urad);
  write_i32_le(payload + 12, value->pitch_ref_urad);
  write_i32_le(payload + 16, value->yaw_vel_ref_urad_s);
  write_i32_le(payload + 20, value->pitch_vel_ref_urad_s);
  write_i32_le(payload + 24, value->yaw_acc_ref_urad_s2);
  write_i32_le(payload + 28, value->pitch_acc_ref_urad_s2);
  return finish_frame(out, frame_size);
}

bool gimbal_v3_decode_reference(const uint8_t *frame, size_t size, gimbal_v3_reference_t *out)
{
  const uint8_t *payload;
  if (out == NULL || !validate_frame(frame, size, GIMBAL_V3_MSG_REFERENCE,
                                     GIMBAL_V3_REFERENCE_PAYLOAD_SIZE)) {
    return false;
  }
  payload = frame + GIMBAL_V3_HEADER_SIZE;
  if ((read_u16_le(payload + 2) & (uint16_t)~GIMBAL_V3_REFERENCE_FLAGS_MASK) != 0u) {
    return false;
  }
  out->pose_epoch = read_u16_le(payload);
  out->flags = read_u16_le(payload + 2);
  out->reference_time_ec_us = read_u32_le(payload + 4);
  out->yaw_ref_urad = read_i32_le(payload + 8);
  out->pitch_ref_urad = read_i32_le(payload + 12);
  out->yaw_vel_ref_urad_s = read_i32_le(payload + 16);
  out->pitch_vel_ref_urad_s = read_i32_le(payload + 20);
  out->yaw_acc_ref_urad_s2 = read_i32_le(payload + 24);
  out->pitch_acc_ref_urad_s2 = read_i32_le(payload + 28);
  return true;
}

static bool state_is_valid(const gimbal_v3_state_t *value)
{
  return value != NULL && value->control_mode <= GIMBAL_V3_CONTROL_MODE_FAULT &&
         (value->status_flags & (uint16_t)~GIMBAL_V3_STATE_STATUS_FLAGS_MASK) == 0u;
}

size_t gimbal_v3_encode_state(uint8_t *out, size_t capacity, uint16_t sequence,
                              uint32_t sender_time_us, const gimbal_v3_state_t *value)
{
  uint8_t *payload;
  const size_t frame_size = begin_frame(out, capacity, GIMBAL_V3_MSG_STATE,
                                        GIMBAL_V3_STATE_PAYLOAD_SIZE, sequence, sender_time_us);
  if (frame_size == 0u || !state_is_valid(value)) {
    return 0u;
  }
  payload = out + GIMBAL_V3_HEADER_SIZE;
  write_u16_le(payload, value->pose_epoch);
  payload[2] = value->control_mode;
  payload[3] = 0u;
  write_u16_le(payload + 4, value->status_flags);
  write_u16_le(payload + 6, value->last_command_sequence);
  write_u16_le(payload + 8, value->command_age_ms);
  write_u16_le(payload + 10, 0u);
  write_u32_le(payload + 12, value->echo_reference_time_ec_us);
  write_i16_le(payload + 16, value->qw_q14);
  write_i16_le(payload + 18, value->qx_q14);
  write_i16_le(payload + 20, value->qy_q14);
  write_i16_le(payload + 22, value->qz_q14);
  write_i32_le(payload + 24, value->yaw_actual_urad);
  write_i32_le(payload + 28, value->pitch_actual_urad);
  write_i32_le(payload + 32, value->yaw_rate_actual_urad_s);
  write_i32_le(payload + 36, value->pitch_rate_actual_urad_s);
  write_u16_le(payload + 40, value->bullet_speed_mm_s);
  write_u16_le(payload + 42, value->bullet_count);
  return finish_frame(out, frame_size);
}

bool gimbal_v3_decode_state(const uint8_t *frame, size_t size, gimbal_v3_state_t *out)
{
  const uint8_t *payload;
  if (out == NULL || !validate_frame(frame, size, GIMBAL_V3_MSG_STATE,
                                     GIMBAL_V3_STATE_PAYLOAD_SIZE)) {
    return false;
  }
  payload = frame + GIMBAL_V3_HEADER_SIZE;
  if (payload[2] > GIMBAL_V3_CONTROL_MODE_FAULT || payload[3] != 0u ||
      (read_u16_le(payload + 4) & (uint16_t)~GIMBAL_V3_STATE_STATUS_FLAGS_MASK) != 0u ||
      read_u16_le(payload + 10) != 0u) {
    return false;
  }
  out->pose_epoch = read_u16_le(payload);
  out->control_mode = payload[2];
  out->status_flags = read_u16_le(payload + 4);
  out->last_command_sequence = read_u16_le(payload + 6);
  out->command_age_ms = read_u16_le(payload + 8);
  out->echo_reference_time_ec_us = read_u32_le(payload + 12);
  out->qw_q14 = read_i16_le(payload + 16);
  out->qx_q14 = read_i16_le(payload + 18);
  out->qy_q14 = read_i16_le(payload + 20);
  out->qz_q14 = read_i16_le(payload + 22);
  out->yaw_actual_urad = read_i32_le(payload + 24);
  out->pitch_actual_urad = read_i32_le(payload + 28);
  out->yaw_rate_actual_urad_s = read_i32_le(payload + 32);
  out->pitch_rate_actual_urad_s = read_i32_le(payload + 36);
  out->bullet_speed_mm_s = read_u16_le(payload + 40);
  out->bullet_count = read_u16_le(payload + 42);
  return true;
}

static bool telemetry_is_valid(const gimbal_v3_telemetry_t *value)
{
  return value != NULL && value->yaw_output_permille >= -1000 &&
         value->yaw_output_permille <= 1000 && value->pitch_output_permille >= -1000 &&
         value->pitch_output_permille <= 1000;
}

size_t gimbal_v3_encode_telemetry(uint8_t *out, size_t capacity, uint16_t sequence,
                                  uint32_t sender_time_us, const gimbal_v3_telemetry_t *value)
{
  uint8_t *payload;
  const size_t frame_size = begin_frame(out, capacity, GIMBAL_V3_MSG_TELEMETRY,
                                        GIMBAL_V3_TELEMETRY_PAYLOAD_SIZE, sequence, sender_time_us);
  if (frame_size == 0u || !telemetry_is_valid(value)) {
    return 0u;
  }
  payload = out + GIMBAL_V3_HEADER_SIZE;
  write_i32_le(payload, value->yaw_position_error_urad);
  write_i32_le(payload + 4, value->pitch_position_error_urad);
  write_i32_le(payload + 8, value->yaw_rate_reference_urad_s);
  write_i32_le(payload + 12, value->pitch_rate_reference_urad_s);
  write_i32_le(payload + 16, value->yaw_rate_error_urad_s);
  write_i32_le(payload + 20, value->pitch_rate_error_urad_s);
  write_i16_le(payload + 24, value->yaw_output_permille);
  write_i16_le(payload + 26, value->pitch_output_permille);
  write_u16_le(payload + 28, value->yaw_encoder);
  write_i16_le(payload + 30, value->pitch_motor_mdeg);
  write_u16_le(payload + 32, value->control_loop_dt_us);
  write_u16_le(payload + 34, value->control_loop_dt_max_us);
  write_u16_le(payload + 36, value->rx_crc_error_count);
  write_u16_le(payload + 38, value->rx_drop_count);
  write_u16_le(payload + 40, value->yaw_saturation_count);
  write_u16_le(payload + 42, value->pitch_saturation_count);
  return finish_frame(out, frame_size);
}

bool gimbal_v3_decode_telemetry(const uint8_t *frame, size_t size, gimbal_v3_telemetry_t *out)
{
  const uint8_t *payload;
  int16_t yaw_output;
  int16_t pitch_output;
  if (out == NULL || !validate_frame(frame, size, GIMBAL_V3_MSG_TELEMETRY,
                                     GIMBAL_V3_TELEMETRY_PAYLOAD_SIZE)) {
    return false;
  }
  payload = frame + GIMBAL_V3_HEADER_SIZE;
  yaw_output = read_i16_le(payload + 24);
  pitch_output = read_i16_le(payload + 26);
  if (yaw_output < -1000 || yaw_output > 1000 || pitch_output < -1000 || pitch_output > 1000) {
    return false;
  }
  out->yaw_position_error_urad = read_i32_le(payload);
  out->pitch_position_error_urad = read_i32_le(payload + 4);
  out->yaw_rate_reference_urad_s = read_i32_le(payload + 8);
  out->pitch_rate_reference_urad_s = read_i32_le(payload + 12);
  out->yaw_rate_error_urad_s = read_i32_le(payload + 16);
  out->pitch_rate_error_urad_s = read_i32_le(payload + 20);
  out->yaw_output_permille = yaw_output;
  out->pitch_output_permille = pitch_output;
  out->yaw_encoder = read_u16_le(payload + 28);
  out->pitch_motor_mdeg = read_i16_le(payload + 30);
  out->control_loop_dt_us = read_u16_le(payload + 32);
  out->control_loop_dt_max_us = read_u16_le(payload + 34);
  out->rx_crc_error_count = read_u16_le(payload + 36);
  out->rx_drop_count = read_u16_le(payload + 38);
  out->yaw_saturation_count = read_u16_le(payload + 40);
  out->pitch_saturation_count = read_u16_le(payload + 42);
  return true;
}

size_t gimbal_v3_encode_sync_request(uint8_t *out, size_t capacity, uint16_t sequence,
                                     uint32_t sender_time_us, const gimbal_v3_sync_request_t *value)
{
  uint8_t *payload;
  const size_t frame_size = begin_frame(out, capacity, GIMBAL_V3_MSG_SYNC_REQUEST,
                                        GIMBAL_V3_SYNC_REQUEST_PAYLOAD_SIZE, sequence, sender_time_us);
  if (frame_size == 0u || value == NULL) {
    return 0u;
  }
  payload = out + GIMBAL_V3_HEADER_SIZE;
  write_u16_le(payload, value->sync_id);
  write_u16_le(payload + 2, 0u);
  write_u32_le(payload + 4, value->t1_vision_us);
  return finish_frame(out, frame_size);
}

bool gimbal_v3_decode_sync_request(const uint8_t *frame, size_t size, gimbal_v3_sync_request_t *out)
{
  const uint8_t *payload;
  if (out == NULL || !validate_frame(frame, size, GIMBAL_V3_MSG_SYNC_REQUEST,
                                     GIMBAL_V3_SYNC_REQUEST_PAYLOAD_SIZE)) {
    return false;
  }
  payload = frame + GIMBAL_V3_HEADER_SIZE;
  if (read_u16_le(payload + 2) != 0u) {
    return false;
  }
  out->sync_id = read_u16_le(payload);
  out->t1_vision_us = read_u32_le(payload + 4);
  return true;
}

size_t gimbal_v3_encode_sync_response(uint8_t *out, size_t capacity, uint16_t sequence,
                                      uint32_t sender_time_us, const gimbal_v3_sync_response_t *value)
{
  uint8_t *payload;
  const size_t frame_size = begin_frame(out, capacity, GIMBAL_V3_MSG_SYNC_RESPONSE,
                                        GIMBAL_V3_SYNC_RESPONSE_PAYLOAD_SIZE, sequence, sender_time_us);
  if (frame_size == 0u || value == NULL) {
    return 0u;
  }
  payload = out + GIMBAL_V3_HEADER_SIZE;
  write_u16_le(payload, value->sync_id);
  write_u16_le(payload + 2, 0u);
  write_u32_le(payload + 4, value->t1_vision_us);
  write_u32_le(payload + 8, value->t2_ec_receive_us);
  write_u32_le(payload + 12, value->t3_ec_send_us);
  return finish_frame(out, frame_size);
}

bool gimbal_v3_decode_sync_response(const uint8_t *frame, size_t size, gimbal_v3_sync_response_t *out)
{
  const uint8_t *payload;
  if (out == NULL || !validate_frame(frame, size, GIMBAL_V3_MSG_SYNC_RESPONSE,
                                     GIMBAL_V3_SYNC_RESPONSE_PAYLOAD_SIZE)) {
    return false;
  }
  payload = frame + GIMBAL_V3_HEADER_SIZE;
  if (read_u16_le(payload + 2) != 0u) {
    return false;
  }
  out->sync_id = read_u16_le(payload);
  out->t1_vision_us = read_u32_le(payload + 4);
  out->t2_ec_receive_us = read_u32_le(payload + 8);
  out->t3_ec_send_us = read_u32_le(payload + 12);
  return true;
}
