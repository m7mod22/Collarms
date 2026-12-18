// encoders.cpp - TCA9548A (0x70) + 6x AS5600 (0x36) I2C polling at 400 kHz

#include "encoders.h"
#include "math_utils.h"
#include <Wire.h>

static void configureWireBus() {
  Wire.setClock(I2C_CLOCK_HZ);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);
  Wire.clearWireTimeoutFlag();
#endif
}

static bool selectTcaChannel(uint8_t channel) {
  if (channel >= 8) return false;
  Wire.beginTransmission((uint8_t)TCA9548A_ADDR);
  Wire.write((uint8_t)(1U << channel));
  uint8_t err = Wire.endTransmission();
#if defined(WIRE_HAS_TIMEOUT)
  if (err != 0 || Wire.getWireTimeoutFlag()) return false;
#else
  if (err != 0) return false;
#endif
  return true;
}

void recoverI2CBus() {
  // 1. Hardware reset pulse on TCA9548A ~RESET (if JP_TCA_RST is installed)
  digitalWrite(TCA_RST_PIN, LOW);
  delayMicroseconds(50);
  digitalWrite(TCA_RST_PIN, HIGH);
  delayMicroseconds(50);

  // 2. Clock out up to 9 SCL pulses in case an AS5600 is holding SDA LOW and JP_TCA_RST is open
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT);
  for (uint8_t i = 0; i < 9; i++) {
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(5);
  }

  // 3. Re-initialize Wire and restore 400 kHz clock & timeout (AVR timeout resets TWBR to 100 kHz)
  Wire.begin();
  configureWireBus();
}

void initEncoders() {
  pinMode(TCA_RST_PIN, OUTPUT);
  digitalWrite(TCA_RST_PIN, HIGH); // Keep TCA9548A ~RESET de-asserted (never analogWrite D44)

  Wire.begin();
  configureWireBus();
}

void resetEncoderTurnTracking(JointState states[NUM_JOINTS]) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    states[i].has_prev_turn   = false;
    states[i].single_turn_deg = 0.0f;
  }
}

bool readRawEncoderDeg(uint8_t jointIdx, float &rawDegOut) {
  if (jointIdx >= NUM_JOINTS) return false;

  if (!selectTcaChannel(jointIdx)) {
#if defined(WIRE_HAS_TIMEOUT)
    if (Wire.getWireTimeoutFlag()) recoverI2CBus();
#endif
    return false;
  }

  Wire.beginTransmission((uint8_t)AS5600_ADDR);
  Wire.write((uint8_t)AS5600_RAW_ANGLE_REG);
  uint8_t err = Wire.endTransmission(false);
#if defined(WIRE_HAS_TIMEOUT)
  if (err != 0 || Wire.getWireTimeoutFlag()) {
    if (Wire.getWireTimeoutFlag()) recoverI2CBus();
    return false;
  }
#else
  if (err != 0) return false;
#endif

  uint8_t n = Wire.requestFrom((uint8_t)AS5600_ADDR, (uint8_t)2);
#if defined(WIRE_HAS_TIMEOUT)
  if (n != 2 || Wire.getWireTimeoutFlag()) {
    if (Wire.getWireTimeoutFlag()) recoverI2CBus();
    return false;
  }
#else
  if (n != 2) return false;
#endif

  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  uint16_t rawCounts = ((hi << 8) | lo) & 0x0FFFU;
  rawDegOut = (float)rawCounts * (360.0f / 4096.0f);
  return true;
}

bool updateAllEncoders(const JointConfig configs[NUM_JOINTS], JointState states[NUM_JOINTS]) {
  bool allOk = true;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    float rawDeg = 0.0f;
    if (readRawEncoderDeg(i, rawDeg)) {
      states[i].raw_enc_deg = rawDeg;
      float singleTurn = configs[i].is_configured
          ? wrapAngleDeg(rawDeg * (float)configs[i].enc_dir - configs[i].enc_offset_deg)
          : wrapAngleDeg(rawDeg);
      updateUnwrappedEncoderDeg(
          singleTurn,
          states[i].single_turn_deg,
          states[i].has_prev_turn,
          states[i].encoder_deg);
      states[i].encoder_ok = true;
    } else {
      states[i].encoder_ok = false;
      allOk = false;
    }
  }
  return allOk;
}
