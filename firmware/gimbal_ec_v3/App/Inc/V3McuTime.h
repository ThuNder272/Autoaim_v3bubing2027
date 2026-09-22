#ifndef V3_MCU_TIME_H
#define V3_MCU_TIME_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Compose a modulo-2^32 microsecond timestamp from the HAL millisecond tick
 * and its continuously running one-millisecond SysTick down-counter.
 * Requires the project's 1 kHz HAL tick with tickless idle disabled.
 * tick_pending means SysTick reached zero but HAL_IncTick() has not run yet.
 */
bool v3_mcu_time_from_systick(
  uint32_t tick_ms,
  uint32_t reload_value,
  uint32_t current_value,
  bool tick_pending,
  uint32_t *time_us);

/*
 * The caller masks SysTick and reads PENDSTSET before and after SysTick->VAL.
 * A changed pending state means rollover crossed the sample and must be retried.
 */
bool v3_mcu_time_sample_needs_retry(
  bool pending_before,
  bool pending_after);

#ifdef __cplusplus
}
#endif

#endif
