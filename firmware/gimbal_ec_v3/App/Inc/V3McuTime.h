#ifndef V3_MCU_TIME_H
#define V3_MCU_TIME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Compose a modulo-2^32 microsecond timestamp from the HAL millisecond tick
 * and its one-millisecond SysTick down-counter. tick_pending means SysTick
 * reloaded but HAL_IncTick() has not run yet.
 */
bool v3_mcu_time_from_systick(
  uint32_t tick_ms,
  uint32_t reload_value,
  uint32_t current_value,
  bool tick_pending,
  uint32_t *time_us);

#ifdef __cplusplus
}
#endif

#endif
