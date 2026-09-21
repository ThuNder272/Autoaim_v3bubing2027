#include "protocol/chain_pair.h"

void chain_tx_log_init(chain_tx_log_t *log) {
  log->count = 0;
  log->head = 0;
  log->next_seq = 0;
}

uint32_t chain_tx_log_push(chain_tx_log_t *log, uint32_t ts_ms, double yaw,
                           double pitch) {
  if (log->count == CHAIN_TX_LOG_CAP) {
    log->head = (uint16_t)((log->head + 1u) % CHAIN_TX_LOG_CAP);
  } else {
    log->count++;
  }

  uint16_t idx =
      (uint16_t)((log->head + log->count - 1u) % CHAIN_TX_LOG_CAP);
  uint32_t seq = log->next_seq++;

  log->rec[idx].cmd_seq = seq;
  log->rec[idx].tx_timestamp_ms = ts_ms;
  log->rec[idx].yaw_deg = yaw;
  log->rec[idx].pitch_deg = pitch;

  return seq;
}

chain_pair_result_t chain_pair_echo(const chain_tx_log_t *log,
                                    uint32_t echoed_ms, uint32_t now_ms) {
  chain_pair_result_t r = {0};
  r.transport_ms = -1.0;
  r.echoed_timestamp_ms = echoed_ms;

  if (echoed_ms == 0) {
    r.no_target_echo = 1;
    return r;
  }

  uint16_t match_count = 0;
  uint32_t matched_seq = 0;

  for (uint16_t i = 0; i < log->count; i++) {
    uint16_t idx = (uint16_t)((log->head + i) % CHAIN_TX_LOG_CAP);
    if (log->rec[idx].tx_timestamp_ms == echoed_ms) {
      match_count++;
      matched_seq = log->rec[idx].cmd_seq;
    }
  }

  if (match_count >= 2) {
    r.collision = 1;
    return r;
  }

  if (match_count == 0) {
    return r;
  }

  r.matched = 1;
  r.cmd_seq = matched_seq;

  uint32_t elapsed = now_ms - echoed_ms;
  r.elapsed_ms = (int32_t)elapsed;

  if (elapsed == 0 || elapsed >= 2000u) {
    r.oow = 1;
    return r;
  }

  r.transport_ms = (double)elapsed / 2.0;
  return r;
}
