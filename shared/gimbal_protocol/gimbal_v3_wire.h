#ifndef GIMBAL_V3_WIRE_H
#define GIMBAL_V3_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GIMBAL_V3_SOF0 0xA5u
#define GIMBAL_V3_SOF1 0x5Au
#define GIMBAL_V3_TAIL0 0x0Du
#define GIMBAL_V3_TAIL1 0x0Au
#define GIMBAL_V3_VERSION 0x03u
#define GIMBAL_V3_MAX_PAYLOAD 128u
#define GIMBAL_V3_FRAME_OVERHEAD 16u

#define GIMBAL_V3_MSG_REFERENCE 0x01u
#define GIMBAL_V3_MSG_SYNC_REQUEST 0x02u
#define GIMBAL_V3_MSG_STATE 0x81u
#define GIMBAL_V3_MSG_TELEMETRY 0x82u
#define GIMBAL_V3_MSG_SYNC_RESPONSE 0x83u

#define GIMBAL_V3_REFERENCE_PAYLOAD_SIZE 32u
#define GIMBAL_V3_STATE_PAYLOAD_SIZE 44u
#define GIMBAL_V3_TELEMETRY_PAYLOAD_SIZE 44u
#define GIMBAL_V3_SYNC_REQUEST_PAYLOAD_SIZE 8u
#define GIMBAL_V3_SYNC_RESPONSE_PAYLOAD_SIZE 16u

#define GIMBAL_V3_REFERENCE_FRAME_SIZE (GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_REFERENCE_PAYLOAD_SIZE)
#define GIMBAL_V3_STATE_FRAME_SIZE (GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_STATE_PAYLOAD_SIZE)
#define GIMBAL_V3_TELEMETRY_FRAME_SIZE (GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_TELEMETRY_PAYLOAD_SIZE)
#define GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE (GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_SYNC_REQUEST_PAYLOAD_SIZE)
#define GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE (GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_SYNC_RESPONSE_PAYLOAD_SIZE)

#define GIMBAL_V3_REFERENCE_FLAGS_MASK 0x003Fu
#define GIMBAL_V3_STATE_STATUS_FLAGS_MASK 0x1FFFu

#define GIMBAL_V3_CONTROL_MODE_MANUAL_OR_IDLE 0u
#define GIMBAL_V3_CONTROL_MODE_AUTO_HOLD 1u
#define GIMBAL_V3_CONTROL_MODE_AUTO_TRACK 2u
#define GIMBAL_V3_CONTROL_MODE_FAULT 3u

typedef struct {
  uint16_t pose_epoch;
  uint16_t flags;
  uint32_t reference_time_ec_us;
  int32_t yaw_ref_urad;
  int32_t pitch_ref_urad;
  int32_t yaw_vel_ref_urad_s;
  int32_t pitch_vel_ref_urad_s;
  int32_t yaw_acc_ref_urad_s2;
  int32_t pitch_acc_ref_urad_s2;
} gimbal_v3_reference_t;

typedef struct {
  uint16_t pose_epoch;
  uint8_t control_mode;
  uint16_t status_flags;
  uint16_t last_command_sequence;
  uint16_t command_age_ms;
  uint32_t echo_reference_time_ec_us;
  int16_t qw_q14;
  int16_t qx_q14;
  int16_t qy_q14;
  int16_t qz_q14;
  int32_t yaw_actual_urad;
  int32_t pitch_actual_urad;
  int32_t yaw_rate_actual_urad_s;
  int32_t pitch_rate_actual_urad_s;
  uint16_t bullet_speed_mm_s;
  uint16_t bullet_count;
} gimbal_v3_state_t;

typedef struct {
  int32_t yaw_position_error_urad;
  int32_t pitch_position_error_urad;
  int32_t yaw_rate_reference_urad_s;
  int32_t pitch_rate_reference_urad_s;
  int32_t yaw_rate_error_urad_s;
  int32_t pitch_rate_error_urad_s;
  int16_t yaw_output_permille;
  int16_t pitch_output_permille;
  uint16_t yaw_encoder;
  int16_t pitch_motor_mdeg;
  uint16_t control_loop_dt_us;
  uint16_t control_loop_dt_max_us;
  uint16_t rx_crc_error_count;
  uint16_t rx_drop_count;
  uint16_t yaw_saturation_count;
  uint16_t pitch_saturation_count;
} gimbal_v3_telemetry_t;

typedef struct {
  uint16_t sync_id;
  uint32_t t1_vision_us;
} gimbal_v3_sync_request_t;

typedef struct {
  uint16_t sync_id;
  uint32_t t1_vision_us;
  uint32_t t2_ec_receive_us;
  uint32_t t3_ec_send_us;
} gimbal_v3_sync_response_t;

typedef struct {
  uint8_t message_type;
  uint16_t payload_length;
  uint16_t sequence;
  uint32_t sender_time_us;
} gimbal_v3_envelope_t;

typedef struct {
  uint8_t bytes[GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_MAX_PAYLOAD];
  size_t size;
  uint8_t message_type;
  uint16_t payload_length;
  uint16_t sequence;
  uint32_t sender_time_us;
} gimbal_v3_frame_t;

typedef struct {
  uint8_t buffer[GIMBAL_V3_FRAME_OVERHEAD + GIMBAL_V3_MAX_PAYLOAD];
  size_t size;
  uint32_t frames_ok;
  uint32_t length_errors;
  uint32_t version_errors;
  uint32_t crc_errors;
  uint32_t tail_errors;
} gimbal_v3_parser_t;

uint16_t gimbal_v3_crc16_ccitt_false(const uint8_t *bytes, size_t size);
bool gimbal_v3_decode_envelope(
  const uint8_t *frame, size_t size, gimbal_v3_envelope_t *out);

void gimbal_v3_parser_init(gimbal_v3_parser_t *parser);
bool gimbal_v3_parser_feed_byte(gimbal_v3_parser_t *parser, uint8_t byte,
                                gimbal_v3_frame_t *out);
bool gimbal_v3_sequence_is_newer(uint16_t candidate, uint16_t previous);

size_t gimbal_v3_encode_reference(uint8_t *out, size_t capacity, uint16_t sequence,
                                  uint32_t sender_time_us, const gimbal_v3_reference_t *value);
bool gimbal_v3_decode_reference(const uint8_t *frame, size_t size, gimbal_v3_reference_t *out);

size_t gimbal_v3_encode_state(uint8_t *out, size_t capacity, uint16_t sequence,
                              uint32_t sender_time_us, const gimbal_v3_state_t *value);
bool gimbal_v3_decode_state(const uint8_t *frame, size_t size, gimbal_v3_state_t *out);

size_t gimbal_v3_encode_telemetry(uint8_t *out, size_t capacity, uint16_t sequence,
                                  uint32_t sender_time_us, const gimbal_v3_telemetry_t *value);
bool gimbal_v3_decode_telemetry(const uint8_t *frame, size_t size, gimbal_v3_telemetry_t *out);

size_t gimbal_v3_encode_sync_request(uint8_t *out, size_t capacity, uint16_t sequence,
                                     uint32_t sender_time_us, const gimbal_v3_sync_request_t *value);
bool gimbal_v3_decode_sync_request(const uint8_t *frame, size_t size,
                                   gimbal_v3_sync_request_t *out);

size_t gimbal_v3_encode_sync_response(uint8_t *out, size_t capacity, uint16_t sequence,
                                      uint32_t sender_time_us, const gimbal_v3_sync_response_t *value);
bool gimbal_v3_decode_sync_response(const uint8_t *frame, size_t size,
                                    gimbal_v3_sync_response_t *out);

#ifdef __cplusplus
}
#endif

#endif
