#ifndef CHAIN_CRC_H
#define CHAIN_CRC_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint8_t chain_crc8(const uint8_t *data, uint16_t length);
#ifdef __cplusplus
}
#endif
#endif
