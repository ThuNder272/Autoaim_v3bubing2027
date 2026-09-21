#ifndef CHAIN_DEBUG_H
#define CHAIN_DEBUG_H

#include <stdint.h>

#ifndef CHAIN_DEBUG_ENABLED
#define CHAIN_DEBUG_ENABLED 0
#endif

#define CHAIN_DEBUG_FRAME_SIZE 56U
#define CHAIN_DEBUG_FRAME_SOF  0xADU
#define CHAIN_DEBUG_FRAME_EOF  0xDAU
#define CHAIN_DEBUG_VERSION    0x01U

#if CHAIN_DEBUG_ENABLED || defined(CHAIN_DEBUG_IMPLEMENTATION)

void chain_debug_note_aim_rx(
    uint32_t tx_timestamp_ms,
    int16_t yaw_centideg,
    int16_t pitch_centideg,
    uint8_t aim_ready,
    uint8_t fire_ready);
void chain_debug_note_yaw_control(int16_t speed_set_rpm, int16_t current_command);
void chain_debug_note_pitch_command(float position_set_deg);
void chain_debug_mark_data_loop(void);
void chain_debug_mark_gimbal_loop(void);
void chain_debug_mark_ammo_loop(void);
void chain_debug_note_uart_tx_busy(void);

#else

#define chain_debug_note_aim_rx(...)        ((void)0)
#define chain_debug_note_yaw_control(...)   ((void)0)
#define chain_debug_note_pitch_command(...) ((void)0)
#define chain_debug_mark_data_loop()        ((void)0)
#define chain_debug_mark_gimbal_loop()      ((void)0)
#define chain_debug_mark_ammo_loop()        ((void)0)
#define chain_debug_note_uart_tx_busy()     ((void)0)

#endif

uint16_t chain_debug_build_frame(uint8_t *frame, uint16_t capacity);

#endif
