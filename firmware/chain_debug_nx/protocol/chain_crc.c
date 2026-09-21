#include "protocol/chain_crc.h"

uint8_t chain_crc8(const uint8_t *data, uint16_t length) {
  uint8_t crc = 0xFF;

  if (length == 0) {
    return crc ^ 0xFF;
  }

  for (uint16_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x1D);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }

  return crc ^ 0xFF;
}
