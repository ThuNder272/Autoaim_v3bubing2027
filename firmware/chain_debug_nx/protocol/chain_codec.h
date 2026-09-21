#ifndef CHAIN_CODEC_H
#define CHAIN_CODEC_H

#include <stdint.h>

typedef struct {
  uint8_t aim_ready;
  uint8_t fire_ready;
  double yaw_deg;
  double pitch_deg;
  uint16_t armor_x;
  uint16_t armor_y;
  uint32_t tx_timestamp_ms;
} chain_aim_cmd_t;

typedef struct {
  uint8_t mode;
  double yaw_deg;
  double pitch_deg;
  uint8_t shoot;
} chain_rxa_t;

typedef struct {
  uint32_t echoed_timestamp_ms;
} chain_rxb_t;

typedef struct {
  uint8_t flags;
  uint16_t telemetry_sequence;
  uint32_t board_tick_ms;
  uint32_t last_aim_rx_tick_ms;
  uint32_t echoed_timestamp_ms;
  uint16_t aim_rx_sequence;
  uint16_t aim_age_ms;
  uint8_t state_bits;
  uint8_t gimbal_step;
  uint8_t ammo_step;
  uint8_t gimbal_period_ms;
  uint8_t ammo_period_ms;
  uint8_t data_period_ms;
  int16_t received_yaw_centideg;
  int16_t received_pitch_centideg;
  int16_t yaw_speed_set_rpm;
  int16_t yaw_speed_feedback_rpm;
  int16_t yaw_current_command;
  int16_t yaw_current_feedback;
  uint16_t yaw_encoder;
  int16_t pitch_position_set_centideg;
  int16_t pitch_position_feedback_centideg;
  int16_t pitch_velocity_x100;
  int16_t pitch_torque_x1000;
  int16_t pitch_mos_temp_x10;
  uint16_t uart_tx_busy_skips;
  uint16_t yaw_setpoint_ecd;
} chain_ad_t;

#ifdef __cplusplus
extern "C" {
#endif

int chain_encode_aim(uint8_t out[16], const chain_aim_cmd_t *cmd);
int chain_decode_aim(const uint8_t in[16], chain_aim_cmd_t *cmd);
int chain_encode_rxa(uint8_t out[8], const chain_rxa_t *msg);
int chain_decode_rxa(const uint8_t in[8], chain_rxa_t *msg);
int chain_encode_rxb(uint8_t out[16], const chain_rxb_t *msg);
int chain_decode_rxb(const uint8_t in[16], chain_rxb_t *msg);
int chain_encode_ad(uint8_t *out, const chain_ad_t *msg);
int chain_decode_ad(const uint8_t *in, chain_ad_t *msg);
int chain_ad_has_yaw_setpoint(const chain_ad_t *msg);

#ifdef __cplusplus
}
#endif

#endif
