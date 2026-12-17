// sensors.cpp - NTC thermistors (A0..A5), Delta-Pen (A8..A13 + D47..D49), Buzzer (D45)

#include "sensors.h"
#include "math_utils.h"

EnvState       gEnv;
DeltaCtrlState gCtrl;

static uint32_t lastEnvPollMs = 0;
static uint8_t  overtempCount[NUM_JOINTS] = {0};

struct DebouncedBtn {
  uint8_t  pin;
  bool     stablePressed;
  bool     lastRawPressed;
  uint32_t lastEdgeMs;
};

static DebouncedBtn btns[3] = {
  {BTN_CLUTCH_PIN, false, false, 0},
  {BTN_GRIP_PIN,   false, false, 0},
  {BTN_START_PIN,  false, false, 0}
};

static uint32_t chirpUntilMs = 0;

void initSensors() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    gEnv.temps_c[i]     = 0.0f;
    gEnv.temp_ok[i]     = false;
    gEnv.currents_ma[i] = 0;
    gCtrl.raw_adc[i]    = 0;
    overtempCount[i]    = 0;
  }
  gEnv.current_ok    = false;
  gEnv.last_stm32_ms = 0;
  gCtrl.clutch_pressed  = false;
  gCtrl.gripper_pressed = false;
  gCtrl.op_pressed      = false;

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(btns[i].pin, INPUT_PULLUP);
  }

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
}

static void pollButtons(uint32_t nowMs) {
  for (uint8_t i = 0; i < 3; i++) {
    bool rawPressed = (digitalRead(btns[i].pin) == LOW);
    if (rawPressed != btns[i].lastRawPressed) {
      btns[i].lastRawPressed = rawPressed;
      btns[i].lastEdgeMs = nowMs;
    }
    if ((nowMs - btns[i].lastEdgeMs) >= BTN_DEBOUNCE_MS) {
      btns[i].stablePressed = rawPressed;
    }
  }
  gCtrl.clutch_pressed  = btns[0].stablePressed;
  gCtrl.gripper_pressed = btns[1].stablePressed;
  gCtrl.op_pressed      = btns[2].stablePressed;
}

uint8_t updateSensors(uint32_t nowMs) {
  // 1. Delta-Pen 6 analog pots (A8..A13) + 3 debounced buttons (D48/49/47)
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint8_t physIdx = POT_CHANNEL_MAP[i];
    if (physIdx >= NUM_JOINTS) physIdx = i;
    gCtrl.raw_adc[i] = (uint16_t)analogRead(POT_PINS[physIdx]);
  }
  pollButtons(nowMs);

  // 2. Motor NTC thermistors (A0..A5) at 25 Hz (NTC_POLL_INTERVAL_MS = 40 ms)
  uint8_t trippedJoint = 0;
  if ((nowMs - lastEnvPollMs) >= NTC_POLL_INTERVAL_MS) {
    lastEnvPollMs = nowMs;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      uint16_t adc = (uint16_t)analogRead(NTC_PINS[i]);
      float c = 0.0f;
      if (ntcAdcToCelsius(adc, c)) {
        if (!gEnv.temp_ok[i]) {
          gEnv.temps_c[i] = c;
        } else {
          gEnv.temps_c[i] = 0.75f * gEnv.temps_c[i] + 0.25f * c; // EMA smooth
        }
        gEnv.temp_ok[i] = true;

        if (gEnv.temps_c[i] >= OVERTEMP_FAULT_C) {
          if (overtempCount[i] < 255) overtempCount[i]++;
          if (overtempCount[i] >= NTC_FAULT_CONSECUTIVE && trippedJoint == 0) {
            trippedJoint = (uint8_t)(i + 1);
          }
        } else {
          overtempCount[i] = 0;
        }
      } else {
        gEnv.temp_ok[i] = false;
        overtempCount[i] = 0;
      }
    }
  }
  return trippedJoint;
}

void triggerBuzzerChirp(uint16_t durationMs) {
  chirpUntilMs = millis() + durationMs;
}

void updateBuzzer(uint32_t nowMs, SystemState state) {
  bool buzz = false;
  if (state == STATE_FAULT) {
    buzz = ((nowMs % 500UL) < 200UL);
  } else if ((int32_t)(chirpUntilMs - nowMs) > 0) {
    buzz = true;
  }
  digitalWrite(BUZZER_PIN, buzz ? HIGH : LOW);
}
