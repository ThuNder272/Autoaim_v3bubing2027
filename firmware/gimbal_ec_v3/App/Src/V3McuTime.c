#include "V3McuTime.h"

#include <stddef.h>

bool v3_mcu_time_from_systick(
  uint32_t tick_ms,
  uint32_t reload_value,
  uint32_t current_value,
  bool tick_pending,
  uint32_t *time_us)
{
  uint32_t effective_tick_ms;
  uint32_t sub_tick_us;
  uint64_t period_counts;
  uint64_t elapsed_counts;

  if (time_us == NULL ||
      reload_value == UINT32_MAX ||
      current_value > reload_value) {
    return false;
  }

  period_counts = (uint64_t)reload_value + 1u;
  effective_tick_ms = tick_ms + (tick_pending ? 1u : 0u);
  if (tick_pending && current_value == 0u) {
    /*
     * SysTick asserts the tick at zero, then reloads on the next clock.
     * Zero belongs exactly to the pending millisecond boundary, not 999 us
     * into the newly pending millisecond.
     */
    sub_tick_us = 0u;
  } else {
    elapsed_counts = (uint64_t)reload_value - current_value;
    sub_tick_us = (uint32_t)(
      elapsed_counts * UINT64_C(1000) / period_counts);
  }
  *time_us = effective_tick_ms * UINT32_C(1000) + sub_tick_us;
  return true;
}

bool v3_mcu_time_sample_needs_retry(
  bool pending_before,
  bool pending_after)
{
  return pending_before != pending_after;
}
