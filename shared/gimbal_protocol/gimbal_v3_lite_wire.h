#ifndef GIMBAL_V3_LITE_WIRE_H
#define GIMBAL_V3_LITE_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GIMBAL_V3_LITE_SOF0 0xA5u
#define GIMBAL_V3_LITE_SOF1 0x5Au

#define GIMBAL_V3_LITE_MSG_COMMAND 0x01u
#define GIMBAL_V3_LITE_MSG_SYNC_REQUEST 0x02u
#define GIMBAL_V3_LITE_MSG_POSE 0x81u
#define GIMBAL_V3_LITE_MSG_SYNC_RESPONSE 0x83u

#define GIMBAL_V3_LITE_COMMAND_FRAME_SIZE 18u
#define GIMBAL_V3_LITE_POSE_FRAME_SIZE 24u
#define GIMBAL_V3_LITE_SYNC_REQUEST_FRAME_SIZE 10u
#define GIMBAL_V3_LITE_SYNC_RESPONSE_FRAME_SIZE 18u
#define GIMBAL_V3_LITE_MAX_FRAME_SIZE GIMBAL_V3_LITE_POSE_FRAME_SIZE

#define GIMBAL_V3_LITE_FLAG_CONTROL_ENABLE 0x01u
#define GIMBAL_V3_LITE_FLAG_TARGET_VALID 0x02u
#define GIMBAL_V3_LITE_FLAG_FIRE_REQUEST 0x04u
#define GIMBAL_V3_LITE_FLAG_REFERENCE_TIME_VALID 0x08u
#define GIMBAL_V3_LITE_COMMAND_FLAGS_MASK 0x0Fu

#define GIMBAL_V3_LITE_STATUS_IMU_VALID 0x01u
#define GIMBAL_V3_LITE_STATUS_ZERO_READY 0x02u
#define GIMBAL_V3_LITE_STATUS_AUTO_ENABLED 0x04u
#define GIMBAL_V3_LITE_STATUS_TARGET_ACTIVE 0x08u
#define GIMBAL_V3_LITE_STATUS_WATCHDOG_HOLD 0x10u
#define GIMBAL_V3_LITE_STATUS_MECHANICAL_LIMIT 0x20u
#define GIMBAL_V3_LITE_STATUS_FIRE_OUTPUT 0x40u
#define GIMBAL_V3_LITE_STATUS_REFERENCE_TIME_FAULT 0x80u

#define GIMBAL_V3_LITE_MODE_MANUAL_IDLE 0u
#define GIMBAL_V3_LITE_MODE_HOLD 1u
#define GIMBAL_V3_LITE_MODE_TRACK 2u
#define GIMBAL_V3_LITE_MODE_FAULT 3u
#define GIMBAL_V3_LITE_MODE_SCAN 4u

typedef struct {
  uint8_t flags;
  uint16_t command_sequence;
  uint8_t pose_epoch;
  uint32_t reference_time_ec_us;
  int16_t aim_yaw_cdeg;
  int16_t aim_pitch_cdeg;
} gimbal_v3_lite_command_t;

typedef struct {
  uint8_t control_mode;
  uint8_t status_flags;
  uint8_t pose_epoch;
  uint16_t ack_command_sequence;
  uint32_t sample_time_ec_us;
  int16_t qw_q14;
  int16_t qx_q14;
  int16_t qy_q14;
  int16_t qz_q14;
  uint16_t command_age_ms;
} gimbal_v3_lite_pose_t;

typedef struct {
  uint8_t sync_id;
  uint32_t t1_vision_us;
} gimbal_v3_lite_sync_request_t;

typedef struct {
  uint8_t sync_id;
  uint32_t t1_vision_us;
  uint32_t t2_ec_receive_us;
  uint32_t t3_ec_send_us;
} gimbal_v3_lite_sync_response_t;

typedef struct {
  uint8_t bytes[GIMBAL_V3_LITE_MAX_FRAME_SIZE];
  size_t size;
  uint8_t message_type;
} gimbal_v3_lite_frame_t;

typedef struct {
  uint8_t buffer[GIMBAL_V3_LITE_MAX_FRAME_SIZE];
  size_t size;
  size_t expected_size;
  uint32_t frames_ok;
  uint32_t crc_errors;
  uint32_t type_errors;
} gimbal_v3_lite_parser_t;

uint16_t gimbal_v3_lite_crc16_ccitt_false(const uint8_t *bytes, size_t size);
bool gimbal_v3_lite_sequence_is_newer(uint16_t candidate, uint16_t previous);
size_t gimbal_v3_lite_frame_size_for_type(uint8_t message_type);

void gimbal_v3_lite_parser_init(gimbal_v3_lite_parser_t *parser);
bool gimbal_v3_lite_parser_feed_byte(
  gimbal_v3_lite_parser_t *parser, uint8_t byte, gimbal_v3_lite_frame_t *out);

size_t gimbal_v3_lite_encode_command(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_command_t *value);
bool gimbal_v3_lite_decode_command(
  const uint8_t *frame, size_t size, gimbal_v3_lite_command_t *out);

size_t gimbal_v3_lite_encode_pose(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_pose_t *value);
bool gimbal_v3_lite_decode_pose(
  const uint8_t *frame, size_t size, gimbal_v3_lite_pose_t *out);

size_t gimbal_v3_lite_encode_sync_request(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_sync_request_t *value);
bool gimbal_v3_lite_decode_sync_request(
  const uint8_t *frame, size_t size, gimbal_v3_lite_sync_request_t *out);

size_t gimbal_v3_lite_encode_sync_response(
  uint8_t *out, size_t capacity, const gimbal_v3_lite_sync_response_t *value);
bool gimbal_v3_lite_decode_sync_response(
  const uint8_t *frame, size_t size, gimbal_v3_lite_sync_response_t *out);

#ifdef __cplusplus
}
#endif

#endif
