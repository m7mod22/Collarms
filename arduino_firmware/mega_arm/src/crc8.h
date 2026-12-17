// crc8.h - CRC-8 (poly 0x07, init 0x00, no reflection, no final XOR)

#ifndef COLLARMS_CRC8_H
#define COLLARMS_CRC8_H

#include <stddef.h>
#include <stdint.h>

static inline uint8_t calcCRC8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (uint8_t)((crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1));
    }
  }
  return crc;
}

#endif
