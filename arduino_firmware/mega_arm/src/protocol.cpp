// protocol.cpp - Strict CRC-8 Protocol 2.1 command parser and telemetry formatter

#include "protocol.h"
#include "crc8.h"
#include "encoders.h"
#include "motion.h"
#include "sensors.h"
#include "stm32_link.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char    rxBuf[HOST_LINE_MAX + 1];
static uint8_t rxIdx      = 0;
static bool    rxOverflow = false;

static bool     watchdogArmed = false;
static uint16_t hbTimeoutMs   = DEFAULT_HB_TIMEOUT_MS;
static uint32_t lastPingMs    = 0;

static uint8_t  badCrcCount    = 0;
static uint32_t badCrcWindowMs = 0;

static uint16_t lastAcceptedSeq = 0;
static char     lastAcceptedVerb[16] = "";

static const char* STATE_STR[] = {
  "BOOT", "IDLE", "MOVING", "JOGGING", "HOMING", "FAULT", "STOPPED"
};

static const char* getErrorName(ErrorCode code) {
  switch (code) {
    case ERR_SYNTAX:         return "SYNTAX";
    case ERR_BAD_VALUE:      return "BAD_VALUE";
    case ERR_UNKNOWN_CMD:    return "UNKNOWN_CMD";
    case ERR_LINE_TOO_LONG:  return "LINE_TOO_LONG";
    case ERR_BAD_CRC:        return "BAD_CRC";
    case ERR_NOT_CONFIGURED: return "NOT_CONFIGURED";
    case ERR_NOT_VALID:      return "NOT_VALID";
    case ERR_OUT_OF_RANGE:   return "OUT_OF_RANGE";
    case ERR_BUSY:           return "BUSY";
    case ERR_FAULTED:        return "FAULTED";
    case ERR_JOINT_RELEASED: return "JOINT_RELEASED";
    case ERR_ENCODER_FAIL:   return "ENCODER_FAIL";
    case ERR_CAL_LIMIT:      return "CAL_LIMIT";
    default:                 return "ERROR";
  }
}

static void formatFloatSafe(float val, uint8_t decimals, char* outBuf, size_t bufSize) {
  (void)bufSize;
  if (isnan(val) || isinf(val) || fabsf(val) > 99999.0f) {
    val = 0.0f;
  }
  float zeroThresh = (decimals >= 4) ? 0.00005f : ((decimals == 1) ? 0.05f : 0.005f);
  if (fabsf(val) < zeroThresh) {
    val = 0.0f;
  }
  dtostrf(val, 1, decimals, outBuf);
  if (outBuf[0] == '-' && atof(outBuf) == 0.0) {
    memmove(outBuf, outBuf + 1, strlen(outBuf));
  }
}

static void sendPacket(const char* body, bool allowDrop = false) {
  size_t len = strlen(body);
  // AVR HardwareSerial TX buffer is 64 bytes (max availableForWrite() == 63).
  // For allowDrop periodic telemetry, skip only if the buffer is backed up (< 32 bytes free).
  if (allowDrop && Serial.availableForWrite() < 32) {
    return;
  }
  uint8_t crc = calcCRC8((const uint8_t*)body, len);
  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X\n", crc);
  Serial.print(body);
  Serial.print(tail);
}

static void sendOK(uint16_t seq, const char* verb) {
  char buf[48];
  snprintf(buf, sizeof(buf), "OK %u %s", seq, verb);
  sendPacket(buf);
}

static void sendERR(uint16_t seq, ErrorCode code, const char* detail = nullptr) {
  char buf[96];
  if (detail && detail[0] != '\0') {
    snprintf(buf, sizeof(buf), "ERR %u %u %s %s", seq, (uint8_t)code, getErrorName(code), detail);
  } else {
    snprintf(buf, sizeof(buf), "ERR %u %u %s", seq, (uint8_t)code, getErrorName(code));
  }
  sendPacket(buf);
}

// ==================== Outgoing Telemetry Senders ====================
void sendReadyMessage() {
  char buf[48];
  snprintf(buf, sizeof(buf), "READY %c %s %u %u", ARM_ID, FW_VERSION, PROTO_VERSION, NUM_JOINTS);
  sendPacket(buf);
}

void sendStatusMessage(const char* text) {
  char buf[96];
  if (text && text[0] != '\0') {
    snprintf(buf, sizeof(buf), "STATUS %s %u %u %u %s",
             STATE_STR[gState], (uint8_t)gFault, gValidMask, gReleasedMask, text);
  } else {
    snprintf(buf, sizeof(buf), "STATUS %s %u %u %u",
             STATE_STR[gState], (uint8_t)gFault, gValidMask, gReleasedMask);
  }
  sendPacket(buf);
}

void sendPosMessage(bool allowDrop) {
  char buf[WIRE_LINE_MAX];
  char num[14];
  strcpy(buf, "POS");

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    formatFloatSafe(gStates[i].planned_deg, 2, num, sizeof(num));
    strcat(buf, " ");
    strcat(buf, num);
  }
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    strcat(buf, " ");
    if (gStates[i].encoder_ok) {
      formatFloatSafe(gStates[i].encoder_deg, 2, num, sizeof(num));
      strcat(buf, num);
    } else {
      strcat(buf, "x");
    }
  }
  sendPacket(buf, allowDrop);
}

void sendEnvMessage() {
  char buf[WIRE_LINE_MAX];
  char num[12];
  strcpy(buf, "ENV");

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    strcat(buf, " ");
    if (gEnv.temp_ok[i]) {
      formatFloatSafe(gEnv.temps_c[i], 1, num, sizeof(num));
      strcat(buf, num);
    } else {
      strcat(buf, "x");
    }
  }
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    strcat(buf, " ");
    if (gEnv.current_ok) {
      snprintf(num, sizeof(num), "%ld", (long)gEnv.currents_ma[i]);
      strcat(buf, num);
    } else {
      strcat(buf, "x");
    }
  }
  sendPacket(buf, true);
}

void sendLossMessage(bool allowDrop) {
  char buf[WIRE_LINE_MAX];
  snprintf(buf, sizeof(buf), "LOSS %lu %lu %lu %lu %lu %lu",
           (unsigned long)gStates[0].lost_steps,
           (unsigned long)gStates[1].lost_steps,
           (unsigned long)gStates[2].lost_steps,
           (unsigned long)gStates[3].lost_steps,
           (unsigned long)gStates[4].lost_steps,
           (unsigned long)gStates[5].lost_steps);
  sendPacket(buf, allowDrop);
}

void sendCtrlMessage() {
  char buf[64];
  snprintf(buf, sizeof(buf), "CTRL %u %u %u %u %u %u %u %u %u",
           (unsigned)gCtrl.raw_adc[0], (unsigned)gCtrl.raw_adc[1],
           (unsigned)gCtrl.raw_adc[2], (unsigned)gCtrl.raw_adc[3],
           (unsigned)gCtrl.raw_adc[4], (unsigned)gCtrl.raw_adc[5],
           gCtrl.clutch_pressed ? 1U : 0U,
           gCtrl.gripper_pressed ? 1U : 0U,
           gCtrl.op_pressed ? 1U : 0U);
  sendPacket(buf, true);
}

void sendDoneMessage(uint16_t seq) {
  char buf[24];
  snprintf(buf, sizeof(buf), "DONE %u", seq);
  sendPacket(buf);
}

void sendEvtLimit(uint8_t jointId) {
  char buf[24];
  snprintf(buf, sizeof(buf), "EVT LIMIT %u", jointId);
  sendPacket(buf);
}

void sendCalResult(uint8_t jointId, long steps, bool beforeOk, float beforeDeg, bool afterOk, float afterDeg) {
  char bStr[12], aStr[12], buf[64];
  if (beforeOk) formatFloatSafe(beforeDeg, 2, bStr, sizeof(bStr));
  else strcpy(bStr, "x");

  if (afterOk) formatFloatSafe(afterDeg, 2, aStr, sizeof(aStr));
  else strcpy(aStr, "x");

  snprintf(buf, sizeof(buf), "CAL %u %ld %s %s", jointId, steps, bStr, aStr);
  sendPacket(buf);
}

// ==================== Strict Parsing Helpers ====================
static bool parseStrictInt(const char* s, long &out) {
  if (!s || *s == '\0') return false;
  char* endPtr = nullptr;
  out = strtol(s, &endPtr, 10);
  return (*endPtr == '\0');
}

static bool parseStrictFloat(const char* s, float &out) {
  if (!s || *s == '\0') return false;
  for (const char* p = s; *p; p++) {
    if ((*p < '0' || *p > '9') && *p != '-' && *p != '.') return false;
  }
  char* endPtr = nullptr;
  out = (float)strtod(s, &endPtr);
  return (*endPtr == '\0' && !isnan(out) && !isinf(out));
}

static int splitTokens(char* str, char* tokens[], int maxTokens) {
  int count = 0;
  char* tok = strtok(str, " ");
  while (tok != nullptr && count < maxTokens) {
    tokens[count++] = tok;
    tok = strtok(nullptr, " ");
  }
  return count;
}

static void acceptCmd(uint16_t seq, const char* verb) {
  lastAcceptedSeq = seq;
  strncpy(lastAcceptedVerb, verb, sizeof(lastAcceptedVerb) - 1);
  lastAcceptedVerb[sizeof(lastAcceptedVerb) - 1] = '\0';
  sendOK(seq, verb);
}

// ==================== Command Execution ====================
static void executeCommand(uint16_t seq, const char* verb, char* argsStr) {
  char* argv[14];
  int argc = splitTokens(argsStr, argv, 14);

  if (strcmp(verb, "PING") == 0) {
    if (argc != 0) { sendERR(seq, ERR_SYNTAX); return; }
    watchdogArmed = true;
    lastPingMs = millis();
    char buf[24];
    snprintf(buf, sizeof(buf), "PONG %u", seq);
    sendPacket(buf);
    return;
  }

  if (lastAcceptedSeq != 0 && seq == lastAcceptedSeq && strcmp(verb, lastAcceptedVerb) == 0) {
    sendOK(seq, verb);
    return;
  }

  if (strcmp(verb, "STOP") == 0) {
    if (argc != 0) { sendERR(seq, ERR_SYNTAX); return; }
    acceptCmd(seq, verb);
    stopAllMotion(true);
    return;
  }
  if (strcmp(verb, "GET_POS") == 0) {
    if (argc != 0) { sendERR(seq, ERR_SYNTAX); return; }
    if (gState == STATE_BOOT) { sendERR(seq, ERR_NOT_CONFIGURED); return; }
    acceptCmd(seq, verb);
    sendPosMessage(false);
    return;
  }
  if (strcmp(verb, "GET_STATUS") == 0) {
    if (argc != 0) { sendERR(seq, ERR_SYNTAX); return; }
    acceptCmd(seq, verb);
    sendStatusMessage();
    return;
  }
  if (strcmp(verb, "SET_SPEED") == 0) {
    if (argc != 1) { sendERR(seq, ERR_SYNTAX); return; }
    float sc;
    if (!parseStrictFloat(argv[0], sc) || sc < 0.01f || sc > 1.00f) {
      sendERR(seq, ERR_BAD_VALUE);
      return;
    }
    setSpeedScale(sc);
    acceptCmd(seq, verb);
    return;
  }

  // FAULT state allows ONLY CLEAR_FAULT (plus always-allowed group above)
  if (gState == STATE_FAULT) {
    if (strcmp(verb, "CLEAR_FAULT") == 0) {
      if (argc != 0) { sendERR(seq, ERR_SYNTAX); return; }
      acceptCmd(seq, verb);
      lastPingMs = millis();
      sendStm32ClearOcp();
      delay(3); // Allow 115200-baud CLEAR_OCP*XX\n (~1.1 ms) to clear STM32 PB12 before checking D2

      if (hasActiveDriverFault()) {
        triggerFault(FAULT_DRIVER_FAULT, "driver fault active");
        return;
      }
      if (isOcAlertLineActive()) {
        triggerFault(FAULT_OVERCURRENT, "oc alert active");
        return;
      }
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        if (gEnv.temp_ok[i] && gEnv.temps_c[i] >= OVERTEMP_FAULT_C) {
          triggerFault(FAULT_OVERTEMP, "motor overtemp");
          return;
        }
      }

      if (!areAllJointsConfigured()) {
        gFault = FAULT_NONE;
        gState = STATE_BOOT;
        sendStatusMessage();
        return;
      }

      if (syncAllFromEncoders()) {
        gFault = FAULT_NONE;
        gState = STATE_STOPPED;
        sendStatusMessage();
      } else {
        triggerFault(FAULT_ENCODER_FAULT, "encoder sync failed");
      }
      return;
    }
    sendERR(seq, ERR_FAULTED);
    return;
  }

  if (strcmp(verb, "CLEAR_FAULT") == 0) {
    sendERR(seq, ERR_BUSY);
    return;
  }

  // Configuration & calibration commands (BOOT, IDLE, STOPPED)
  if (strcmp(verb, "CFG") == 0) {
    if ((gState != STATE_BOOT && gState != STATE_IDLE && gState != STATE_STOPPED) || isCalibrationActive()) {
      sendERR(seq, ERR_BUSY); return;
    }
    if (argc != 11) { sendERR(seq, ERR_SYNTAX); return; }

    long jId, encDir, dirInv;
    float spd, minD, maxD, vmax, amax, offset, deadband, kp;
    if (!parseStrictInt(argv[0], jId) || jId < 1 || jId > NUM_JOINTS ||
        !parseStrictFloat(argv[1], spd) || spd <= 0.0f ||
        !parseStrictFloat(argv[2], minD) || !parseStrictFloat(argv[3], maxD) ||
        maxD <= minD || (maxD - minD) > 720.0f ||
        !parseStrictFloat(argv[4], vmax) || vmax <= 0.0f ||
        !parseStrictFloat(argv[5], amax) || amax <= 0.0f ||
        !parseStrictFloat(argv[6], offset) ||
        !parseStrictInt(argv[7], encDir) || (encDir != 1 && encDir != -1) ||
        !parseStrictInt(argv[8], dirInv) || (dirInv != 0 && dirInv != 1) ||
        !parseStrictFloat(argv[9], deadband) || deadband < 0.0f ||
        !parseStrictFloat(argv[10], kp) || kp < 0.0f || kp > 1.0f) {
      sendERR(seq, ERR_BAD_VALUE);
      return;
    }

    uint8_t idx = (uint8_t)(jId - 1);
    gConfigs[idx] = {spd, minD, maxD, vmax, amax, offset, (int8_t)encDir, (uint8_t)dirInv, deadband, kp, true};
    acceptCmd(seq, verb);
    return;
  }

  if (strcmp(verb, "CFG_SYS") == 0) {
    if ((gState != STATE_BOOT && gState != STATE_IDLE && gState != STATE_STOPPED) || isCalibrationActive()) {
      sendERR(seq, ERR_BUSY); return;
    }
    if (argc != 1 && argc != 2) { sendERR(seq, ERR_SYNTAX); return; }
    long t;
    if (!parseStrictInt(argv[0], t) || t < 100 || t > 1000) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    if (argc == 2) {
      long ocp;
      if (!parseStrictInt(argv[1], ocp) || ocp < 200 || ocp > 10000) {
        sendERR(seq, ERR_BAD_VALUE); return;
      }
      setOcpLimitMa((int32_t)ocp);
    }
    hbTimeoutMs = (uint16_t)t;
    acceptCmd(seq, verb);
    return;
  }

  if (strcmp(verb, "CFG_DONE") == 0) {
    if ((gState != STATE_BOOT && gState != STATE_IDLE && gState != STATE_STOPPED) || isCalibrationActive()) {
      sendERR(seq, ERR_BUSY); return;
    }
    if (argc != 0) { sendERR(seq, ERR_SYNTAX); return; }
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      if (!gConfigs[i].is_configured) {
        sendERR(seq, ERR_NOT_CONFIGURED);
        return;
      }
    }
    resetEncoderTurnTracking(gStates);
    syncAllFromEncoders();
    gState = STATE_IDLE;
    acceptCmd(seq, verb);
    triggerBuzzerChirp(60);
    sendStatusMessage();
    return;
  }

  if (strcmp(verb, "STEP_RAW") == 0) {
    if (gState != STATE_BOOT && gState != STATE_IDLE && gState != STATE_STOPPED) {
      sendERR(seq, ERR_BUSY); return;
    }
    if (argc != 2) { sendERR(seq, ERR_SYNTAX); return; }
    long jId, steps;
    if (!parseStrictInt(argv[0], jId) || jId < 1 || jId > NUM_JOINTS ||
        !parseStrictInt(argv[1], steps) || steps == 0) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    if (labs(steps) > 4000L) { sendERR(seq, ERR_CAL_LIMIT); return; }
    ErrorCode err;
    if (!startStepRaw((uint8_t)(jId - 1), steps, err)) {
      sendERR(seq, err); return;
    }
    acceptCmd(seq, verb);
    return;
  }

  // Gripper (IDLE, MOVING, JOGGING, STOPPED)
  if (strcmp(verb, "GRIPPER") == 0) {
    if (gState == STATE_BOOT || gState == STATE_HOMING) {
      sendERR(seq, (gState == STATE_BOOT) ? ERR_NOT_CONFIGURED : ERR_BUSY);
      return;
    }
    if (argc != 1) { sendERR(seq, ERR_SYNTAX); return; }
    long pct;
    if (!parseStrictInt(argv[0], pct) || pct < 0 || pct > 100) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    setGripper((int)pct);
    acceptCmd(seq, verb);
    return;
  }

  if (strcmp(verb, "RELEASE") == 0) {
    if ((gState != STATE_IDLE && gState != STATE_STOPPED) || isCalibrationActive()) {
      sendERR(seq, (gState == STATE_BOOT) ? ERR_NOT_CONFIGURED : ERR_BUSY); return;
    }
    if (argc != 1) { sendERR(seq, ERR_SYNTAX); return; }
    long jId;
    if (!parseStrictInt(argv[0], jId) || jId < 0 || jId > NUM_JOINTS) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    acceptCmd(seq, verb);
    releaseJoints((uint8_t)jId);
    return;
  }

  if (strcmp(verb, "ENGAGE") == 0) {
    if (gState != STATE_IDLE && gState != STATE_STOPPED) {
      sendERR(seq, (gState == STATE_BOOT) ? ERR_NOT_CONFIGURED : ERR_BUSY); return;
    }
    if (argc != 1) { sendERR(seq, ERR_SYNTAX); return; }
    long jId;
    if (!parseStrictInt(argv[0], jId) || jId < 0 || jId > NUM_JOINTS) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    ErrorCode err;
    if (!engageJoints((uint8_t)jId, err)) {
      sendERR(seq, err); return;
    }
    acceptCmd(seq, verb);
    return;
  }

  if (strcmp(verb, "MOVE") == 0) {
    if (gState != STATE_IDLE && gState != STATE_STOPPED && gState != STATE_MOVING) {
      sendERR(seq, (gState == STATE_BOOT) ? ERR_NOT_CONFIGURED : ERR_BUSY); return;
    }
    if (argc != 7) { sendERR(seq, ERR_SYNTAX, "expected 7 numbers"); return; }
    float tgt[NUM_JOINTS], spd;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      if (!parseStrictFloat(argv[i], tgt[i])) { sendERR(seq, ERR_BAD_VALUE); return; }
    }
    if (!parseStrictFloat(argv[6], spd) || spd <= 0.0f) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    ErrorCode err;
    if (!startMove(seq, tgt, spd, err)) {
      sendERR(seq, err); return;
    }
    acceptCmd(seq, verb);
    return;
  }

  if (strcmp(verb, "JOG") == 0) {
    if (gState != STATE_IDLE && gState != STATE_STOPPED && gState != STATE_JOGGING) {
      sendERR(seq, (gState == STATE_BOOT) ? ERR_NOT_CONFIGURED : ERR_BUSY); return;
    }
    if (argc != 2) { sendERR(seq, ERR_SYNTAX); return; }
    long jId;
    float vel;
    if (!parseStrictInt(argv[0], jId) || jId < 1 || jId > NUM_JOINTS ||
        !parseStrictFloat(argv[1], vel)) {
      sendERR(seq, ERR_BAD_VALUE); return;
    }
    ErrorCode err;
    if (!startJog((uint8_t)(jId - 1), vel, err)) {
      sendERR(seq, err); return;
    }
    acceptCmd(seq, verb);
    return;
  }

  if (strcmp(verb, "HOME") == 0) {
    if (gState != STATE_IDLE && gState != STATE_STOPPED) {
      sendERR(seq, (gState == STATE_BOOT) ? ERR_NOT_CONFIGURED : ERR_BUSY); return;
    }
    long jId = 0;
    if (argc == 1) {
      if (!parseStrictInt(argv[0], jId) || jId < 0 || jId > NUM_JOINTS) {
        sendERR(seq, ERR_BAD_VALUE); return;
      }
    } else if (argc != 0) {
      sendERR(seq, ERR_SYNTAX); return;
    }
    ErrorCode err;
    if (!startHome(seq, (uint8_t)jId, err)) {
      sendERR(seq, err); return;
    }
    acceptCmd(seq, verb);
    return;
  }

  sendERR(seq, ERR_UNKNOWN_CMD);
}

static void recordBadCrc() {
  uint32_t now = millis();
  if ((now - badCrcWindowMs) > 1000UL) {
    badCrcWindowMs = now;
    badCrcCount = 0;
  }
  badCrcCount++;
  sendERR(0, ERR_BAD_CRC);
  if (badCrcCount > 5) {
    triggerFault(FAULT_COMM_ERROR, "repeated crc errors");
  }
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

static void processLine(char* line) {
  char* star = strrchr(line, '*');
  if (!star || star == line) { recordBadCrc(); return; }
  int hi = hexVal(star[1]);
  int lo = hexVal(star[2]);
  if (hi < 0 || lo < 0 || star[3] != '\0') { recordBadCrc(); return; }

  size_t bodyLen = (size_t)(star - line);
  uint8_t expected = (uint8_t)((hi << 4) | lo);
  if (calcCRC8((const uint8_t*)line, bodyLen) != expected) {
    recordBadCrc();
    return;
  }

  *star = '\0';
  if (line[0] != '#') { sendERR(0, ERR_SYNTAX); return; }

  char* space = strchr(line, ' ');
  if (!space) { sendERR(0, ERR_SYNTAX); return; }
  *space = '\0';

  long seqLong;
  if (!parseStrictInt(line + 1, seqLong) || seqLong < 1 || seqLong > 65535L) {
    sendERR(0, ERR_SYNTAX);
    return;
  }
  uint16_t seq = (uint16_t)seqLong;

  char* rest = space + 1;
  while (*rest == ' ') rest++;
  if (*rest == '\0') { sendERR(seq, ERR_SYNTAX); return; }

  char* verbEnd = strchr(rest, ' ');
  char* argsStr = (char*)"";
  if (verbEnd) {
    *verbEnd = '\0';
    argsStr = verbEnd + 1;
  }
  executeCommand(seq, rest, argsStr);
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (rxOverflow) {
        rxOverflow = false;
        rxIdx = 0;
        sendERR(0, ERR_LINE_TOO_LONG);
      } else if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        rxIdx = 0;
        processLine(rxBuf);
      }
      continue;
    }
    if (!rxOverflow) {
      if (rxIdx < HOST_LINE_MAX) {
        rxBuf[rxIdx++] = c;
      } else {
        rxOverflow = true;
      }
    }
  }
}

void checkWatchdog(uint32_t nowMs) {
  if (!watchdogArmed) return;
  if ((nowMs - lastPingMs) > hbTimeoutMs && gState != STATE_FAULT) {
    triggerFault(FAULT_HEARTBEAT_TIMEOUT, "heartbeat timeout");
  }
}
