#include "protocol/chain_codec.h"
#include "protocol/chain_crc.h"
#include "protocol/chain_proto.h"

#include <math.h>
#include <stddef.h>

static void write_u8(uint8_t *buf, int offset, uint8_t val) {
  buf[offset] = val;
}

static uint8_t read_u8(const uint8_t *buf, int offset) {
  return buf[offset];
}

static void write_u16_le(uint8_t *buf, int offset, uint16_t val) {
  buf[offset] = (uint8_t)(val & 0xFFu);
  buf[offset + 1] = (uint8_t)((val >> 8) & 0xFFu);
}

static uint16_t read_u16_le(const uint8_t *buf, int offset) {
  return (uint16_t)buf[offset] | ((uint16_t)buf[offset + 1] << 8);
}

static void write_u32_le(uint8_t *buf, int offset, uint32_t val) {
  buf[offset] = (uint8_t)(val & 0xFFu);
  buf[offset + 1] = (uint8_t)((val >> 8) & 0xFFu);
  buf[offset + 2] = (uint8_t)((val >> 16) & 0xFFu);
  buf[offset + 3] = (uint8_t)((val >> 24) & 0xFFu);
}

static uint32_t read_u32_le(const uint8_t *buf, int offset) {
  return (uint32_t)buf[offset] | ((uint32_t)buf[offset + 1] << 8) |
         ((uint32_t)buf[offset + 2] << 16) | ((uint32_t)buf[offset + 3] << 24);
}

static void write_i16_le(uint8_t *buf, int offset, int16_t val) {
  write_u16_le(buf, offset, (uint16_t)val);
}

static int16_t read_i16_le(const uint8_t *buf, int offset) {
  return (int16_t)read_u16_le(buf, offset);
}

static double clamp_double(double val, double lo, double hi) {
  if (val < lo) {
    return lo;
  }
  if (val > hi) {
    return hi;
  }
  return val;
}

static int16_t deg_to_centideg(double deg) {
  double scaled = round(deg * CHAIN_ANGLE_SCALE);
  if (scaled < -32768.0) {
    return -32768;
  }
  if (scaled > 32767.0) {
    return 32767;
  }
  return (int16_t)scaled;
}

static double centideg_to_deg(int16_t centideg) {
  return (double)centideg / CHAIN_ANGLE_SCALE;
}

static uint16_t deg_to_raw(double deg) {
  double clamped = clamp_double(deg, -180.0, 180.0);
  double raw = round((clamped + 180.0) / 360.0 * 65535.0);
  if (raw < 0.0) {
    return 0;
  }
  if (raw > 65535.0) {
    return 65535;
  }
  return (uint16_t)raw;
}

static double raw_to_deg(uint16_t raw) {
  return (double)raw * 360.0 / 65535.0 - 180.0;
}

int chain_encode_aim(uint8_t out[16], const chain_aim_cmd_t *cmd) {
  if (out == NULL || cmd == NULL) {
    return -1;
  }

  write_u8(out, 0, CHAIN_AIM_SOF);
  write_u8(out, 1, cmd->aim_ready);
  write_u8(out, 2, 0); /* fire_ready forced 0 on wire */
  write_i16_le(out, 3, deg_to_centideg(cmd->yaw_deg));
  write_i16_le(out, 5, deg_to_centideg(cmd->pitch_deg));
  write_u16_le(out, 7, cmd->armor_x);
  write_u16_le(out, 9, cmd->armor_y);
  write_u32_le(out, 11, cmd->tx_timestamp_ms);
  write_u8(out, 15, CHAIN_AIM_EOF);
  return 0;
}

int chain_decode_aim(const uint8_t in[16], chain_aim_cmd_t *cmd) {
  if (in == NULL || cmd == NULL) {
    return -1;
  }
  if (read_u8(in, 0) != CHAIN_AIM_SOF || read_u8(in, 15) != CHAIN_AIM_EOF) {
    return -1;
  }

  cmd->aim_ready = read_u8(in, 1);
  cmd->fire_ready = read_u8(in, 2);
  cmd->yaw_deg = centideg_to_deg(read_i16_le(in, 3));
  cmd->pitch_deg = centideg_to_deg(read_i16_le(in, 5));
  cmd->armor_x = read_u16_le(in, 7);
  cmd->armor_y = read_u16_le(in, 9);
  cmd->tx_timestamp_ms = read_u32_le(in, 11);
  return 0;
}

int chain_encode_rxa(uint8_t out[8], const chain_rxa_t *msg) {
  if (out == NULL || msg == NULL) {
    return -1;
  }

  write_u8(out, 0, CHAIN_RXA_SOF);
  write_u8(out, 1, msg->mode);
  write_u16_le(out, 2, deg_to_raw(msg->yaw_deg));
  write_u16_le(out, 4, deg_to_raw(msg->pitch_deg));
  write_u8(out, 6, msg->shoot);
  write_u8(out, 7, CHAIN_RXA_EOF);
  return 0;
}

int chain_decode_rxa(const uint8_t in[8], chain_rxa_t *msg) {
  if (in == NULL || msg == NULL) {
    return -1;
  }
  if (read_u8(in, 0) != CHAIN_RXA_SOF || read_u8(in, 7) != CHAIN_RXA_EOF) {
    return -1;
  }

  msg->mode = read_u8(in, 1);
  msg->yaw_deg = raw_to_deg(read_u16_le(in, 2));
  msg->pitch_deg = raw_to_deg(read_u16_le(in, 4));
  msg->shoot = read_u8(in, 6);
  return 0;
}

int chain_encode_rxb(uint8_t out[16], const chain_rxb_t *msg) {
  if (out == NULL || msg == NULL) {
    return -1;
  }

  write_u8(out, 0, CHAIN_RXB_SOF);
  write_u8(out, 1, CHAIN_RXB_VER);
  write_u32_le(out, 2, msg->echoed_timestamp_ms);
  for (int i = 6; i <= 14; i++) {
    write_u8(out, i, 0);
  }
  write_u8(out, 15, CHAIN_RXB_EOF);
  return 0;
}

int chain_decode_rxb(const uint8_t in[16], chain_rxb_t *msg) {
  if (in == NULL || msg == NULL) {
    return -1;
  }
  if (read_u8(in, 0) != CHAIN_RXB_SOF || read_u8(in, 1) != CHAIN_RXB_VER ||
      read_u8(in, 15) != CHAIN_RXB_EOF) {
    return -1;
  }

  msg->echoed_timestamp_ms = read_u32_le(in, 2);
  return 0;
}

int chain_encode_ad(uint8_t *out, const chain_ad_t *msg) {
  if (out == NULL || msg == NULL) {
    return -1;
  }

  write_u8(out, 0, CHAIN_AD_SOF);
  write_u8(out, 1, CHAIN_AD_VER);
  write_u8(out, 2, (uint8_t)CHAIN_AD_SIZE);
  write_u8(out, 3, (uint8_t)(msg->flags | 0x80u));
  write_u16_le(out, 4, msg->telemetry_sequence);
  write_u32_le(out, 6, msg->board_tick_ms);
  write_u32_le(out, 10, msg->last_aim_rx_tick_ms);
  write_u32_le(out, 14, msg->echoed_timestamp_ms);
  write_u16_le(out, 18, msg->aim_rx_sequence);
  write_u16_le(out, 20, msg->aim_age_ms);
  write_u8(out, 22, msg->state_bits);
  write_u8(out, 23, msg->gimbal_step);
  write_u8(out, 24, msg->ammo_step);
  write_u8(out, 25, msg->gimbal_period_ms);
  write_u8(out, 26, msg->ammo_period_ms);
  write_u8(out, 27, msg->data_period_ms);
  write_i16_le(out, 28, msg->received_yaw_centideg);
  write_i16_le(out, 30, msg->received_pitch_centideg);
  write_i16_le(out, 32, msg->yaw_speed_set_rpm);
  write_i16_le(out, 34, msg->yaw_speed_feedback_rpm);
  write_i16_le(out, 36, msg->yaw_current_command);
  write_i16_le(out, 38, msg->yaw_current_feedback);
  write_u16_le(out, 40, msg->yaw_encoder);
  write_i16_le(out, 42, msg->pitch_position_set_centideg);
  write_i16_le(out, 44, msg->pitch_position_feedback_centideg);
  write_i16_le(out, 46, msg->pitch_velocity_x100);
  write_i16_le(out, 48, msg->pitch_torque_x1000);
  write_i16_le(out, 50, msg->pitch_mos_temp_x10);
  write_u16_le(out, 52, msg->uart_tx_busy_skips);
  write_u16_le(out, 54, msg->yaw_setpoint_ecd);
  write_u8(out, (int)CHAIN_AD_SIZE - 2, chain_crc8(out, CHAIN_AD_SIZE - 2u));
  write_u8(out, (int)CHAIN_AD_SIZE - 1, CHAIN_AD_EOF);
  return 0;
}

int chain_decode_ad(const uint8_t *in, chain_ad_t *msg) {
  if (in == NULL || msg == NULL) {
    return -1;
  }
  const uint8_t ver = read_u8(in, 1);
  const uint8_t length = read_u8(in, 2);
  /* Reject unknown versions (including v0x01) by byte[1]. CRC/EOF come from
   * byte[2]: CRC at length-2 covering [0..length-3], EOF at length-1. */
  if (read_u8(in, 0) != CHAIN_AD_SOF || ver != CHAIN_AD_VER ||
      length != CHAIN_AD_SIZE) {
    return -1;
  }
  const unsigned crc_off = (unsigned)length - 2u;
  const unsigned eof_off = (unsigned)length - 1u;
  if (read_u8(in, (int)eof_off) != CHAIN_AD_EOF) {
    return -1;
  }
  if (read_u8(in, (int)crc_off) != chain_crc8(in, crc_off)) {
    return -1;
  }

  msg->flags = read_u8(in, 3);
  msg->telemetry_sequence = read_u16_le(in, 4);
  msg->board_tick_ms = read_u32_le(in, 6);
  msg->last_aim_rx_tick_ms = read_u32_le(in, 10);
  msg->echoed_timestamp_ms = read_u32_le(in, 14);
  msg->aim_rx_sequence = read_u16_le(in, 18);
  msg->aim_age_ms = read_u16_le(in, 20);
  msg->state_bits = read_u8(in, 22);
  msg->gimbal_step = read_u8(in, 23);
  msg->ammo_step = read_u8(in, 24);
  msg->gimbal_period_ms = read_u8(in, 25);
  msg->ammo_period_ms = read_u8(in, 26);
  msg->data_period_ms = read_u8(in, 27);
  msg->received_yaw_centideg = read_i16_le(in, 28);
  msg->received_pitch_centideg = read_i16_le(in, 30);
  msg->yaw_speed_set_rpm = read_i16_le(in, 32);
  msg->yaw_speed_feedback_rpm = read_i16_le(in, 34);
  msg->yaw_current_command = read_i16_le(in, 36);
  msg->yaw_current_feedback = read_i16_le(in, 38);
  msg->yaw_encoder = read_u16_le(in, 40);
  msg->pitch_position_set_centideg = read_i16_le(in, 42);
  msg->pitch_position_feedback_centideg = read_i16_le(in, 44);
  msg->pitch_velocity_x100 = read_i16_le(in, 46);
  msg->pitch_torque_x1000 = read_i16_le(in, 48);
  msg->pitch_mos_temp_x10 = read_i16_le(in, 50);
  msg->uart_tx_busy_skips = read_u16_le(in, 52);
  msg->yaw_setpoint_ecd = read_u16_le(in, 54);
  return 0;
}

int chain_ad_has_yaw_setpoint(const chain_ad_t *msg) {
  if (msg == NULL) {
    return 0;
  }
  return msg->yaw_setpoint_ecd != CHAIN_YAW_SETPOINT_NONE ? 1 : 0;
}
