#ifndef CHAIN_PARSER_H
#define CHAIN_PARSER_H

#include "protocol/chain_codec.h"
#include <stdint.h>

typedef enum {
  CHAIN_FRAME_RXA = 1,
  CHAIN_FRAME_RXB = 2,
  CHAIN_FRAME_AD = 3
} chain_frame_kind_t;

typedef struct {
  chain_frame_kind_t kind;
  chain_rxa_t rxa;
  chain_rxb_t rxb;
  chain_ad_t ad;
} chain_rx_frame_t;

typedef struct {
  uint8_t buf[512];
  uint16_t length;
  uint32_t rxa_ok, rxb_ok, ad_ok;
  uint32_t rxa_bad, rxb_bad, ad_bad, noise_bytes;
  chain_rx_frame_t queue[16];
  uint8_t queue_head;
  uint8_t queue_count;
} chain_parser_t;

#ifdef __cplusplus
extern "C" {
#endif

void chain_parser_init(chain_parser_t *p);
void chain_parser_push(chain_parser_t *p, const uint8_t *data, uint16_t n);
int chain_parser_pop(chain_parser_t *p, chain_rx_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif
