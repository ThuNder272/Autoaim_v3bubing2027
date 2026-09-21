#include "protocol/chain_parser.h"
#include "protocol/chain_proto.h"

#include <stddef.h>
#include <string.h>

#define CHAIN_PARSER_QUEUE_CAP 16u

static void parser_queue_push(chain_parser_t *p, const chain_rx_frame_t *frame) {
  if (p->queue_count >= CHAIN_PARSER_QUEUE_CAP) {
    p->queue_head = (uint8_t)((p->queue_head + 1u) % CHAIN_PARSER_QUEUE_CAP);
    p->queue_count--;
    p->noise_bytes++;
  }

  const uint8_t tail =
      (uint8_t)((p->queue_head + p->queue_count) % CHAIN_PARSER_QUEUE_CAP);
  p->queue[tail] = *frame;
  p->queue_count++;
}

static int parser_queue_pop(chain_parser_t *p, chain_rx_frame_t *out) {
  if (p->queue_count == 0) {
    return 0;
  }

  *out = p->queue[p->queue_head];
  p->queue_head = (uint8_t)((p->queue_head + 1u) % CHAIN_PARSER_QUEUE_CAP);
  p->queue_count--;
  return 1;
}

static void parser_consume(chain_parser_t *p, uint16_t n) {
  if (n >= p->length) {
    p->length = 0;
    return;
  }

  memmove(p->buf, p->buf + n, p->length - n);
  p->length -= n;
}

static void parser_enqueue(chain_parser_t *p, chain_frame_kind_t kind,
                           const void *payload) {
  chain_rx_frame_t frame;
  memset(&frame, 0, sizeof(frame));
  frame.kind = kind;

  switch (kind) {
  case CHAIN_FRAME_RXA:
    frame.rxa = *(const chain_rxa_t *)payload;
    p->rxa_ok++;
    break;
  case CHAIN_FRAME_RXB:
    frame.rxb = *(const chain_rxb_t *)payload;
    p->rxb_ok++;
    break;
  case CHAIN_FRAME_AD:
    frame.ad = *(const chain_ad_t *)payload;
    p->ad_ok++;
    break;
  default:
    return;
  }

  parser_queue_push(p, &frame);
}

static void parser_scan(chain_parser_t *p) {
  while (p->length > 0) {
    const uint8_t sof = p->buf[0];

    if (sof == CHAIN_RXA_SOF) {
      if (p->length < CHAIN_RXA_SIZE) {
        break;
      }

      chain_rxa_t rxa;
      if (chain_decode_rxa(p->buf, &rxa) == 0) {
        parser_enqueue(p, CHAIN_FRAME_RXA, &rxa);
        parser_consume(p, CHAIN_RXA_SIZE);
      } else {
        parser_consume(p, 1);
        p->rxa_bad++;
      }
      continue;
    }

    if (sof == CHAIN_RXB_SOF) {
      if (p->length < CHAIN_RXB_SIZE) {
        break;
      }

      if (p->buf[1] != CHAIN_RXB_VER) {
        parser_consume(p, 1);
        p->rxb_bad++;
        continue;
      }

      chain_rxb_t rxb;
      if (chain_decode_rxb(p->buf, &rxb) == 0) {
        parser_enqueue(p, CHAIN_FRAME_RXB, &rxb);
        parser_consume(p, CHAIN_RXB_SIZE);
      } else {
        parser_consume(p, 1);
        p->rxb_bad++;
      }
      continue;
    }

    if (sof == CHAIN_AD_SOF) {
      if (p->length < 3) {
        break;
      }

      const uint8_t ver = p->buf[1];
      const uint8_t frame_len = p->buf[2];
      if (ver != CHAIN_AD_VER || frame_len != CHAIN_AD_SIZE) {
        parser_consume(p, 1);
        p->ad_bad++;
        continue;
      }
      if (p->length < frame_len) {
        break;
      }

      chain_ad_t ad;
      if (chain_decode_ad(p->buf, &ad) == 0) {
        parser_enqueue(p, CHAIN_FRAME_AD, &ad);
        parser_consume(p, frame_len);
      } else {
        parser_consume(p, 1);
        p->ad_bad++;
      }
      continue;
    }

    parser_consume(p, 1);
    p->noise_bytes++;
  }
}

void chain_parser_init(chain_parser_t *p) {
  if (p == NULL) {
    return;
  }

  memset(p, 0, sizeof(*p));
}

void chain_parser_push(chain_parser_t *p, const uint8_t *data, uint16_t n) {
  if (p == NULL || data == NULL || n == 0) {
    return;
  }

  const uint16_t space = (uint16_t)(sizeof(p->buf) - p->length);
  if (n > space) {
    n = space;
  }
  if (n == 0) {
    return;
  }

  memcpy(p->buf + p->length, data, n);
  p->length += n;
  parser_scan(p);
}

int chain_parser_pop(chain_parser_t *p, chain_rx_frame_t *out) {
  if (p == NULL || out == NULL) {
    return 0;
  }

  return parser_queue_pop(p, out);
}
