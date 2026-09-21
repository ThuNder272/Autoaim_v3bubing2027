#define CHAIN_DEBUG_IMPLEMENTATION
#include "chain_debug.h"

#include <math.h>
#include <stddef.h>

#include "main.h"
#include "Ammo.h"
#include "Gimbal.h"
#include "UART_miniPC.h"
#include "c2c.h"
#include "chain_codec.h"
#include "motor.h"
#include "remote_control.h"

#if CHAIN_DEBUG_ENABLED

extern data_miniPC_aim_t data_miniPC_aim;
extern data_motor_t data_motor;
extern data_rc_t data_rc;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern gimbal_step_e gimbal_step;
extern ammo_step_e ammo_step;

typedef struct
{
    volatile uint32_t last_rx_tick_ms;
    volatile uint32_t last_tx_timestamp_ms;
    volatile uint16_t rx_sequence;
    volatile uint8_t have_rx;
    volatile int16_t rx_yaw_centideg;
    volatile int16_t rx_pitch_centideg;
    volatile uint8_t aim_ready;
    volatile uint8_t fire_ready;
    volatile int16_t yaw_speed_set_rpm;
    volatile int16_t yaw_current_command;
    volatile int16_t pitch_position_set_centideg;
    volatile uint32_t data_last_tick_ms;
    volatile uint32_t gimbal_last_tick_ms;
    volatile uint32_t ammo_last_tick_ms;
    volatile uint8_t data_period_ms;
    volatile uint8_t gimbal_period_ms;
    volatile uint8_t ammo_period_ms;
    volatile uint16_t uart_tx_busy_skips;
    uint16_t telemetry_sequence;
} chain_debug_state_t;

static chain_debug_state_t debug_state = {0};

static uint8_t clamp_u8(uint32_t value)
{
    return value > 255U ? 255U : (uint8_t)value;
}

static int16_t clamp_i16_from_float(float value)
{
    if (!isfinite(value))
    {
        return 0;
    }
    if (value > 32767.0f)
    {
        return 32767;
    }
    if (value < -32768.0f)
    {
        return -32768;
    }
    return (int16_t)lroundf(value);
}

static void mark_loop(volatile uint32_t *last_tick, volatile uint8_t *period)
{
    const uint32_t now = HAL_GetTick();
    if (*last_tick != 0U)
    {
        *period = clamp_u8(now - *last_tick);
    }
    *last_tick = now;
}

void chain_debug_note_aim_rx(
    uint32_t tx_timestamp_ms,
    int16_t yaw_centideg,
    int16_t pitch_centideg,
    uint8_t aim_ready,
    uint8_t fire_ready)
{
    /* Data_Task scans an old DMA buffer repeatedly. Count only a new host timestamp,
       otherwise the debug counter would measure parser calls rather than received frames. */
    if (debug_state.have_rx != 0U && tx_timestamp_ms == debug_state.last_tx_timestamp_ms)
    {
        return;
    }
    debug_state.last_rx_tick_ms = HAL_GetTick();
    debug_state.last_tx_timestamp_ms = tx_timestamp_ms;
    debug_state.rx_yaw_centideg = yaw_centideg;
    debug_state.rx_pitch_centideg = pitch_centideg;
    debug_state.aim_ready = aim_ready;
    debug_state.fire_ready = fire_ready;
    debug_state.rx_sequence++;
    debug_state.have_rx = 1U;
}

void chain_debug_note_yaw_control(int16_t speed_set_rpm, int16_t current_command)
{
    debug_state.yaw_speed_set_rpm = speed_set_rpm;
    debug_state.yaw_current_command = current_command;
}

void chain_debug_note_pitch_command(float position_set_deg)
{
    debug_state.pitch_position_set_centideg = clamp_i16_from_float(position_set_deg * 100.0f);
}

void chain_debug_mark_data_loop(void)
{
    mark_loop(&debug_state.data_last_tick_ms, &debug_state.data_period_ms);
}

void chain_debug_mark_gimbal_loop(void)
{
    mark_loop(&debug_state.gimbal_last_tick_ms, &debug_state.gimbal_period_ms);
}

void chain_debug_mark_ammo_loop(void)
{
    mark_loop(&debug_state.ammo_last_tick_ms, &debug_state.ammo_period_ms);
}

void chain_debug_note_uart_tx_busy(void)
{
    debug_state.uart_tx_busy_skips++;
}

uint16_t chain_debug_build_frame(uint8_t *frame, uint16_t capacity)
{
    chain_ad_t ad = {0};

    if (frame == NULL || capacity < CHAIN_DEBUG_FRAME_SIZE)
    {
        return 0U;
    }

    const uint32_t now = HAL_GetTick();
    const uint16_t yaw_ecd = data_motor.yaw_motor_measure[0].ecd;

    if (debug_state.have_rx != 0U)
    {
        ad.flags |= 0x01U;
    }
    if (yaw_ecd >= YAW_POS_MAX || yaw_ecd <= YAW_POS_MIN)
    {
        ad.flags |= 0x02U;
    }
    if (debug_state.pitch_position_set_centideg >= (int16_t)(PITCH_POS_SCAN_MAX * 100) ||
        debug_state.pitch_position_set_centideg <= (int16_t)(PITCH_POS_SCAN_MIN * 100))
    {
        ad.flags |= 0x04U;
    }
    if (debug_state.yaw_current_command >= 29999 || debug_state.yaw_current_command <= -29999)
    {
        ad.flags |= 0x08U;
    }

    ad.telemetry_sequence = debug_state.telemetry_sequence++;
    ad.board_tick_ms = now;
    ad.last_aim_rx_tick_ms = debug_state.last_rx_tick_ms;
    ad.echoed_timestamp_ms = debug_state.last_tx_timestamp_ms;
    ad.aim_rx_sequence = debug_state.rx_sequence;
    ad.aim_age_ms =
        debug_state.have_rx != 0U
            ? (uint16_t)((now - debug_state.last_rx_tick_ms) > 65535U
                             ? 65535U
                             : (now - debug_state.last_rx_tick_ms))
            : 65535U;
    ad.state_bits =
        (uint8_t)((debug_state.aim_ready != 0U ? 0x01U : 0U) |
                  (debug_state.fire_ready != 0U ? 0x02U : 0U) |
                  ((data_rc.status_gimbal & 0x03U) << 2) |
                  ((data_rc.status_ammo & 0x03U) << 4) |
                  ((data_c2g_gimbal.c2c_info_gimbal_power != 0U ? 1U : 0U) << 6) |
                  ((data_c2g_gimbal.c2c_info_ammo_power != 0U ? 1U : 0U) << 7));
    ad.gimbal_step = (uint8_t)gimbal_step;
    ad.ammo_step = (uint8_t)ammo_step;
    ad.gimbal_period_ms = debug_state.gimbal_period_ms;
    ad.ammo_period_ms = debug_state.ammo_period_ms;
    ad.data_period_ms = debug_state.data_period_ms;
    ad.received_yaw_centideg = debug_state.rx_yaw_centideg;
    ad.received_pitch_centideg = debug_state.rx_pitch_centideg;
    ad.yaw_speed_set_rpm = debug_state.yaw_speed_set_rpm;
    ad.yaw_speed_feedback_rpm = data_motor.yaw_motor_measure[0].speed_rpm;
    ad.yaw_current_command = debug_state.yaw_current_command;
    ad.yaw_current_feedback = data_motor.yaw_motor_measure[0].given_current;
    ad.yaw_encoder = yaw_ecd;
    ad.pitch_position_set_centideg = debug_state.pitch_position_set_centideg;
    ad.pitch_position_feedback_centideg =
        clamp_i16_from_float(data_motor.Pit_motor_measure.pos * 100.0f);
    ad.pitch_velocity_x100 = clamp_i16_from_float(data_motor.Pit_motor_measure.vel * 100.0f);
    ad.pitch_torque_x1000 = clamp_i16_from_float(data_motor.Pit_motor_measure.tor * 1000.0f);
    ad.pitch_mos_temp_x10 = clamp_i16_from_float(data_motor.Pit_motor_measure.T_mos * 10.0f);
    ad.uart_tx_busy_skips = debug_state.uart_tx_busy_skips;

    if (chain_encode_ad(frame, &ad) != 0)
    {
        return 0U;
    }

    return CHAIN_DEBUG_FRAME_SIZE;
}

#else

void chain_debug_note_aim_rx(
    uint32_t tx_timestamp_ms,
    int16_t yaw_centideg,
    int16_t pitch_centideg,
    uint8_t aim_ready,
    uint8_t fire_ready)
{
    (void)tx_timestamp_ms;
    (void)yaw_centideg;
    (void)pitch_centideg;
    (void)aim_ready;
    (void)fire_ready;
}

void chain_debug_note_yaw_control(int16_t speed_set_rpm, int16_t current_command)
{
    (void)speed_set_rpm;
    (void)current_command;
}

void chain_debug_note_pitch_command(float position_set_deg)
{
    (void)position_set_deg;
}

void chain_debug_mark_data_loop(void) {}
void chain_debug_mark_gimbal_loop(void) {}
void chain_debug_mark_ammo_loop(void) {}
void chain_debug_note_uart_tx_busy(void) {}

uint16_t chain_debug_build_frame(uint8_t *frame, uint16_t capacity)
{
    (void)frame;
    (void)capacity;
    return 0U;
}

#endif
