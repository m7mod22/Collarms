// mega_arm.ino - Collarms_Firmware_V1 main non-blocking scheduler for PCB v2 (arm_controller_24v)

#include <Arduino.h>
#include <Wire.h>
#include "src/config.h"
#include "src/types.h"
#include "src/encoders.h"
#include "src/sensors.h"
#include "src/stm32_link.h"
#include "src/motion.h"
#include "src/protocol.h"

static uint32_t lastEncMs    = 0;
static uint32_t lastSensMs   = 0;
static uint32_t lastPosMs    = 0;
static uint32_t lastEnvMs    = 0;
static uint32_t lastLossMs   = 0;
static uint32_t lastCtrlMs   = 0;
static uint32_t lastStatusMs = 0;
static uint32_t lastReadyMs  = 0;
static uint8_t  encFailCount = 0;

void setup() {
  Serial.begin(SERIAL_BAUD);
  initEncoders();
  initSensors();
  initStm32Link();
  initMotion();

  // Stagger telemetry frames so 64-byte AVR TX buffer drains cleanly between frames
  uint32_t t = millis();
  lastPosMs  = t;
  lastCtrlMs = t + 7UL;
  lastEnvMs  = t + 14UL;
  lastLossMs = t + 21UL;
}

void loop() {
  uint32_t now = millis();

  // 1. Poll host USB serial (never blocks)
  pollSerial();

  // 2. Poll STM32F103C8T6 Serial1 & D2 INT0 hardware overcurrent alert
  uint8_t ocpJoint = 0;
  int32_t ocpMa = 0;
  if (pollStm32Link(now, ocpJoint, ocpMa) && gState != STATE_FAULT) {
    char msg[32];
    if (ocpJoint > 0) {
      snprintf(msg, sizeof(msg), "overcurrent j%u %ldmA", (unsigned)ocpJoint, (long)ocpMa);
    } else {
      snprintf(msg, sizeof(msg), "overcurrent irq");
    }
    triggerFault(FAULT_OVERCURRENT, msg);
  }

  // 3. Check dead-man PING watchdog
  checkWatchdog(now);

  // 4. Read 6x AS5600 encoders via TCA9548A at 100 Hz (glitch-tolerant during motion)
  if ((now - lastEncMs) >= ENC_INTERVAL_MS) {
    bool allOk = updateAllEncoders(gConfigs, gStates);
    lastEncMs = millis(); // Anchor after I2C scan so a timeout never starves pollSerial()
    if (!allOk) {
      if (encFailCount < 255) encFailCount++;
      if (encFailCount >= ENC_FAIL_CONSECUTIVE &&
          (gState == STATE_MOVING || gState == STATE_JOGGING || gState == STATE_HOMING)) {
        triggerFault(FAULT_ENCODER_FAULT, "encoder read failed");
      }
    } else {
      encFailCount = 0;
    }
  }

  // 5. Read Delta-Pen (50 Hz) & NTC thermistors (25 Hz)
  if ((now - lastSensMs) >= SENS_INTERVAL_MS) {
    lastSensMs = now;
    uint8_t hotJoint = updateSensors(now);
    if (hotJoint > 0 && gState != STATE_FAULT) {
      char msg[24];
      snprintf(msg, sizeof(msg), "overtemp j%u", (unsigned)hotJoint);
      triggerFault(FAULT_OVERTEMP, msg);
    }
  }

  // 6. Update motion profiles, DRV8825 ~FAULT check, and active buzzer
  updateMotion(now);
  updateBuzzer(now, gState);

  // 7. Periodic telemetry (non-blocking; staggered across 20 ms window)
  now = millis();
  if (gState == STATE_BOOT) {
    if ((now - lastReadyMs) >= READY_INTERVAL_MS) {
      lastReadyMs = now;
      sendReadyMessage();
    }
  } else {
    if ((now - lastPosMs) >= POS_INTERVAL_MS) {
      lastPosMs = now;
      sendPosMessage(true);
    }
    if ((now - lastCtrlMs) >= CTRL_INTERVAL_MS) {
      lastCtrlMs = now;
      sendCtrlMessage();
    }
    if ((now - lastEnvMs) >= ENV_INTERVAL_MS) {
      lastEnvMs = now;
      sendEnvMessage();
    }
    if ((now - lastLossMs) >= LOSS_INTERVAL_MS) {
      lastLossMs = now;
      sendLossMessage(true);
    }
    if ((now - lastStatusMs) >= STATUS_INTERVAL_MS) {
      lastStatusMs = now;
      sendStatusMessage();
    }
  }
}
