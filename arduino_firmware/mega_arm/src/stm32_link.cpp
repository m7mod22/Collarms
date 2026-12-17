// stm32_link.cpp - Non-blocking Serial1 parser & D2 INT0 hardware overcurrent handler

#include "stm32_link.h"
#include "sensors.h"
#include "stm32_proto.h"
#include "crc8.h"
#include <stdio.h>
#include <string.h>

static volatile bool ocIrqFlag = false;
static uint32_t linkBootMs = 0;
static int32_t gOcpLimitMa = DEFAULT_OCP_MA;
static uint8_t lastOcpJoint = 0;
static int32_t lastOcpMa    = 0;

static char stmBuf[80];
static uint8_t stmIdx = 0;

static void onOcAlertIsr() {
  ocIrqFlag = true;
}

static void sendStm32Packet(const char* body) {
  size_t len = strlen(body);
  uint8_t crc = calcCRC8((const uint8_t*)body, len);
  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X\n", crc);
  // Critical control packets (SET_OCP / CLEAR_OCP) wait briefly for TX buffer room
  uint32_t startUs = micros();
  while ((size_t)Serial1.availableForWrite() < (len + 4) && (micros() - startUs) < 2000UL) {
  }
  Serial1.print(body);
  Serial1.print(tail);
}

void initStm32Link() {
  Serial1.begin(STM32_UART_BAUD);
  // Explicitly ensure D19 (RX1) has NO internal pull-up toward 5V against STM32 3.3V TX
  pinMode(19, INPUT);
  pinMode(OC_ALERT_PIN, INPUT_PULLUP); // STM32 PB12 drives HIGH idle, LOW on OCP trip

  linkBootMs = millis();
  ocIrqFlag = false;
  attachInterrupt(digitalPinToInterrupt(OC_ALERT_PIN), onOcAlertIsr, FALLING);
}

bool isOcAlertLineActive() {
  if ((millis() - linkBootMs) < OC_BOOT_MASK_MS) return false;
  return (digitalRead(OC_ALERT_PIN) == LOW);
}

void setOcpLimitMa(int32_t limitMa) {
  if (limitMa < 200L) limitMa = 200L;
  if (limitMa > 10000L) limitMa = 10000L;
  gOcpLimitMa = limitMa;

  char body[64];
  int32_t nema17Cap = (limitMa < NEMA17_OCP_CAP_MA) ? limitMa : NEMA17_OCP_CAP_MA;
  snprintf(body, sizeof(body), "SET_OCP %ld %ld %ld %ld %ld %ld",
           (long)nema17Cap, (long)limitMa, (long)nema17Cap,
           (long)nema17Cap, (long)nema17Cap, (long)nema17Cap);
  sendStm32Packet(body);
}

int32_t getOcpLimitMa() {
  return gOcpLimitMa;
}

void sendStm32ClearOcp() {
  noInterrupts();
  ocIrqFlag = false;
  interrupts();
  lastOcpJoint = 0;
  lastOcpMa    = 0;
  sendStm32Packet("CLEAR_OCP");
}

bool pollStm32Link(uint32_t nowMs, uint8_t &jointOut, int32_t &maOut) {
  jointOut = lastOcpJoint;
  maOut    = lastOcpMa;

  // 1. Always drain Serial1 FIRST so OCP <joint> <mA> and I <c1..c6> stay fresh even while D2 is LOW
  bool ocpTripped = false;
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\r') continue;
    if (c == '\n') {
      stmBuf[stmIdx] = '\0';
      stmIdx = 0;

      int32_t parsedMa[NUM_JOINTS];
      uint8_t ocpJ = 0;
      int32_t ocpVal = 0;
      Stm32FrameType ftype = parseStm32Frame(stmBuf, parsedMa, ocpJ, ocpVal);

      if (ftype == STM32_FRAME_CURRENTS) {
        gEnv.current_ok = true;
        gEnv.last_stm32_ms = nowMs;
        for (uint8_t i = 0; i < NUM_JOINTS; i++) {
          gEnv.currents_ma[i] = parsedMa[i];
          int32_t thresh = (i == 1) ? gOcpLimitMa :
                           ((gOcpLimitMa < NEMA17_OCP_CAP_MA) ? gOcpLimitMa : NEMA17_OCP_CAP_MA);
          if (parsedMa[i] > thresh && !ocpTripped) {
            ocpTripped = true;
            lastOcpJoint = (uint8_t)(i + 1);
            lastOcpMa    = parsedMa[i];
            jointOut     = lastOcpJoint;
            maOut        = lastOcpMa;
          }
        }
      } else if (ftype == STM32_FRAME_OCP) {
        ocpTripped   = true;
        lastOcpJoint = ocpJ;
        lastOcpMa    = ocpVal;
        jointOut     = lastOcpJoint;
        maOut        = lastOcpMa;
      }
    } else if (stmIdx < sizeof(stmBuf) - 1) {
      stmBuf[stmIdx++] = c;
    } else {
      stmIdx = 0;
    }
  }

  if (gEnv.current_ok && (nowMs - gEnv.last_stm32_ms) > STM32_STALE_MS) {
    gEnv.current_ok = false;
  }

  // 2. Check hardware OC_ALERT (masked briefly during STM32 boot)
  if ((nowMs - linkBootMs) < OC_BOOT_MASK_MS) {
    noInterrupts();
    ocIrqFlag = false;
    interrupts();
  } else if (ocIrqFlag || digitalRead(OC_ALERT_PIN) == LOW) {
    noInterrupts();
    ocIrqFlag = false;
    interrupts();
    jointOut = lastOcpJoint;
    maOut    = lastOcpMa;
    return true;
  }

  return ocpTripped;
}
