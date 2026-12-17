// stm32_proto.h - Pure CRC-8 parser for STM32F103C8T6 <-> Mega Serial1 frames

#ifndef COLLARMS_STM32_PROTO_H
#define COLLARMS_STM32_PROTO_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "crc8.h"

enum Stm32FrameType : uint8_t {
  STM32_FRAME_INVALID = 0,
  STM32_FRAME_CURRENTS,
  STM32_FRAME_OCP,
  STM32_FRAME_PONG
};

static inline int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

static inline Stm32FrameType parseStm32Frame(
    const char* rawLine,
    int32_t outMa[NUM_JOINTS],
    uint8_t &ocpJointOut,
    int32_t &ocpMaOut) {
  if (!rawLine) return STM32_FRAME_INVALID;
  const char* star = strrchr(rawLine, '*');
  if (!star || star == rawLine) return STM32_FRAME_INVALID;

  int hi = hexNibble(star[1]);
  int lo = hexNibble(star[2]);
  if (hi < 0 || lo < 0 || star[3] != '\0') return STM32_FRAME_INVALID;

  size_t bodyLen = (size_t)(star - rawLine);
  if (bodyLen == 0 || bodyLen >= 80) return STM32_FRAME_INVALID;

  uint8_t expectedCrc = (uint8_t)((hi << 4) | lo);
  if (calcCRC8((const uint8_t*)rawLine, bodyLen) != expectedCrc) {
    return STM32_FRAME_INVALID;
  }

  char buf[80];
  memcpy(buf, rawLine, bodyLen);
  buf[bodyLen] = '\0';

  char* savePtr = nullptr;
  char* verb = strtok_r(buf, " ", &savePtr);
  if (!verb) return STM32_FRAME_INVALID;

  if (strcmp(verb, "I") == 0) {
    int32_t vals[NUM_JOINTS];
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      char* tok = strtok_r(nullptr, " ", &savePtr);
      if (!tok) return STM32_FRAME_INVALID;
      char* endP = nullptr;
      long v = strtol(tok, &endP, 10);
      if (*endP != '\0' || v < 0 || v > 20000L) return STM32_FRAME_INVALID;
      vals[i] = (int32_t)v;
    }
    if (strtok_r(nullptr, " ", &savePtr) != nullptr) return STM32_FRAME_INVALID;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      outMa[i] = vals[i];
    }
    return STM32_FRAME_CURRENTS;
  }

  if (strcmp(verb, "OCP") == 0) {
    char* jTok = strtok_r(nullptr, " ", &savePtr);
    char* mTok = strtok_r(nullptr, " ", &savePtr);
    if (!jTok || !mTok || strtok_r(nullptr, " ", &savePtr) != nullptr) {
      return STM32_FRAME_INVALID;
    }
    char* endJ = nullptr;
    char* endM = nullptr;
    long j = strtol(jTok, &endJ, 10);
    long ma = strtol(mTok, &endM, 10);
    if (*endJ != '\0' || *endM != '\0' || j < 1 || j > NUM_JOINTS || ma < 0) {
      return STM32_FRAME_INVALID;
    }
    ocpJointOut = (uint8_t)j;
    ocpMaOut = (int32_t)ma;
    return STM32_FRAME_OCP;
  }

  if (strcmp(verb, "PONG") == 0) {
    return STM32_FRAME_PONG;
  }

  return STM32_FRAME_INVALID;
}

#endif
