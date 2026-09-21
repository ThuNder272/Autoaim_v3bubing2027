#ifndef CHAIN_PAIR_H
#define CHAIN_PAIR_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t cmd_seq;
  uint32_t tx_timestamp_ms;
  double yaw_deg;
  double pitch_deg;
} chain_tx_record_t;

typedef struct {
  int matched;
  int collision;
  int no_target_echo;
  int oow;
  uint32_t cmd_seq;
  uint32_t echoed_timestamp_ms;
  int32_t elapsed_ms;
  double transport_ms;
} chain_pair_result_t;

#define CHAIN_TX_LOG_CAP 512
typedef struct {
  chain_tx_record_t rec[CHAIN_TX_LOG_CAP];
  uint16_t count;
  uint16_t head;
  uint32_t next_seq;
} chain_tx_log_t;

void chain_tx_log_init(chain_tx_log_t *log);
uint32_t chain_tx_log_push(chain_tx_log_t *log, uint32_t ts_ms, double yaw,
                           double pitch);
chain_pair_result_t chain_pair_echo(const chain_tx_log_t *log,
                                    uint32_t echoed_ms, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
#endif
