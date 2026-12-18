// motion.cpp - Direct-port Timer1 10kHz DDA step engine & Timer5 HW PWM gripper (D46 OC5A)

#include "motion.h"
#include "encoders.h"
#include "math_utils.h"
#include "protocol.h"
#include "sensors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

SystemState gState        = STATE_BOOT;
FaultCode   gFault        = FAULT_NONE;
uint8_t     gValidMask    = 0;
uint8_t     gReleasedMask = 0;

JointConfig gConfigs[NUM_JOINTS];
JointState  gStates[NUM_JOINTS];

static float gSpeedScale = 1.0f;

struct FastOutPin {
  volatile uint8_t* reg;
  uint8_t           mask;
};

static FastOutPin stepPortPins[NUM_JOINTS];
static FastOutPin dirPortPins[NUM_JOINTS];
static bool       currentDirPinHigh[NUM_JOINTS] = {false};

struct JointMotion {
  long     target_steps;
  float    current_vel_steps_s;
  float    target_vel_steps_s;
  float    max_vel_steps_s;
  float    accel_steps_s2;
  uint32_t last_jog_ms;
  bool     limit_evt_sent;
  volatile int32_t isr_rate_fp;      // 16.16 fixed-point steps per ISR tick
  volatile int32_t isr_accum_fp;
  volatile int8_t  isr_dir;          // +1 or -1
  volatile bool    isr_use_target;   // True for position moves (MOVE/HOME/STEP_RAW/IDLE corr)
  volatile long    isr_target_steps; // Exact ISR stop target to prevent overshoot
};

static JointMotion mJoints[NUM_JOINTS];
static uint16_t    activeMoveSeq = 0;

// Raw calibration tracking
static bool     calActive         = false;
static uint8_t  calJointIdx       = 0;
static long     calStepsRequested = 0;
static float    calEncBefore      = 0.0f;
static bool     calEncBeforeOk    = false;

static uint32_t lastVelUpdateMs   = 0;
static uint32_t lastCorrMs        = 0;
static uint32_t faultLowSinceMs[NUM_JOINTS] = {0};

static inline void fastPinHigh(const FastOutPin &p) {
  *p.reg |= p.mask;
}

static inline void fastPinLow(const FastOutPin &p) {
  *p.reg &= (uint8_t)(~p.mask);
}

static void applyDriverEnables() {
  // Joint 2 (TB6600) has dedicated ENA+ on D39; J1,3,4,5,6 share ~EN on D34
  bool j2Released       = (gReleasedMask & (1U << 1)) != 0;
  bool drvGroupReleased = (gReleasedMask & 0x3DU) != 0;
  digitalWrite(TB2_ENA_PIN, j2Released ? DRIVER_DISABLE_LEVEL : DRIVER_ENABLE_LEVEL);
  digitalWrite(DRV_EN_PIN,  drvGroupReleased ? DRIVER_DISABLE_LEVEL : DRIVER_ENABLE_LEVEL);
}

static bool setDriverDir(uint8_t idx, int8_t dir) {
  bool positive = (dir >= 0);
  if (gConfigs[idx].is_configured && gConfigs[idx].dir_inv) {
    positive = !positive;
  }
  bool changed = (currentDirPinHigh[idx] != positive);
  if (changed) {
    currentDirPinHigh[idx] = positive;
    if (positive) {
      fastPinHigh(dirPortPins[idx]);
    } else {
      fastPinLow(dirPortPins[idx]);
    }
  }
  return changed;
}

// ==================== Timer1 10 kHz Direct-Port Step Generator ====================
ISR(TIMER1_COMPA_vect) {
  uint8_t steppedMask = 0;

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    int32_t rate = mJoints[i].isr_rate_fp;
    if (rate <= 0) continue;

    if (mJoints[i].isr_use_target) {
      long cur = gStates[i].step_count;
      long tgt = mJoints[i].isr_target_steps;
      if (cur == tgt) {
        mJoints[i].isr_rate_fp = 0;
        continue;
      }
      // Guarantee ISR never steps past target even if direction flipped slightly late
      if ((tgt > cur && mJoints[i].isr_dir < 0) || (tgt < cur && mJoints[i].isr_dir > 0)) {
        mJoints[i].isr_rate_fp = 0;
        continue;
      }
    }

    mJoints[i].isr_accum_fp += rate;
    if (mJoints[i].isr_accum_fp >= 65536L) {
      mJoints[i].isr_accum_fp -= 65536L;
      fastPinHigh(stepPortPins[i]);
      gStates[i].step_count += mJoints[i].isr_dir;
      steppedMask |= (uint8_t)(1U << i);
    }
  }

  if (steppedMask != 0) {
    // Guarantee >= 4 us pulse width (DRV8825 >= 1.9 us, TB6600 6N137 >= 2.2 us)
    delayMicroseconds(STEP_PULSE_US);
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      if (steppedMask & (1U << i)) {
        fastPinLow(stepPortPins[i]);
      }
    }
  }
}

void initMotion() {
  pinMode(DRV_EN_PIN, OUTPUT);
  digitalWrite(DRV_EN_PIN, DRIVER_DISABLE_LEVEL);
  pinMode(TB2_ENA_PIN, OUTPUT);
  digitalWrite(TB2_ENA_PIN, DRIVER_DISABLE_LEVEL);

  pinMode(DRV_M0_PIN, OUTPUT);
  pinMode(DRV_M1_PIN, OUTPUT);
  pinMode(DRV_M2_PIN, OUTPUT);
  digitalWrite(DRV_M0_PIN, DRV_MICROSTEP_M0 ? HIGH : LOW);
  digitalWrite(DRV_M1_PIN, DRV_MICROSTEP_M1 ? HIGH : LOW);
  digitalWrite(DRV_M2_PIN, DRV_MICROSTEP_M2 ? HIGH : LOW);

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint8_t sp = JOINT_STEP_PINS[i];
    uint8_t dp = JOINT_DIR_PINS[i];

    pinMode(sp, OUTPUT);
    pinMode(dp, OUTPUT);
    digitalWrite(sp, LOW);
    digitalWrite(dp, LOW);
    currentDirPinHigh[i] = false;

    stepPortPins[i].reg  = portOutputRegister(digitalPinToPort(sp));
    stepPortPins[i].mask = digitalPinToBitMask(sp);
    dirPortPins[i].reg   = portOutputRegister(digitalPinToPort(dp));
    dirPortPins[i].mask  = digitalPinToBitMask(dp);

    if (FAULT_PINS[i] != 0) {
      pinMode(FAULT_PINS[i], INPUT_PULLUP);
    }

    gConfigs[i].steps_per_deg  = defaultStepsPerDeg(i);
    gConfigs[i].min_deg        = DEFAULT_JOINT_MIN_DEG[i];
    gConfigs[i].max_deg        = DEFAULT_JOINT_MAX_DEG[i];
    gConfigs[i].vmax_deg_s     = DEFAULT_JOINT_VMAX_DEG_S[i];
    gConfigs[i].amax_deg_s2    = DEFAULT_JOINT_AMAX_DEG_S2[i];
    gConfigs[i].enc_offset_deg = DEFAULT_JOINT_ENC_OFFSET_DEG[i];
    gConfigs[i].enc_dir        = DEFAULT_JOINT_ENC_DIR[i];
    gConfigs[i].dir_inv        = DEFAULT_JOINT_DIR_INV[i];
    gConfigs[i].deadband_deg   = DEFAULT_DEADBAND_DEG;
    gConfigs[i].kp             = DEFAULT_KP;
    gConfigs[i].is_configured  = true;

    gStates[i].step_count      = 0;
    gStates[i].planned_deg     = 0.0f;
    gStates[i].encoder_deg     = 0.0f;
    gStates[i].single_turn_deg = 0.0f;
    gStates[i].raw_enc_deg     = 0.0f;
    gStates[i].has_prev_turn   = false;
    gStates[i].encoder_ok      = false;
    gStates[i].lost_steps      = 0UL;

    mJoints[i].target_steps        = 0;
    mJoints[i].current_vel_steps_s = 0.0f;
    mJoints[i].target_vel_steps_s  = 0.0f;
    mJoints[i].max_vel_steps_s     = 0.0f;
    mJoints[i].accel_steps_s2      = 0.0f;
    mJoints[i].last_jog_ms         = 0;
    mJoints[i].limit_evt_sent      = false;
    mJoints[i].isr_rate_fp         = 0;
    mJoints[i].isr_accum_fp        = 0;
    mJoints[i].isr_dir             = 1;
    mJoints[i].isr_use_target      = true;
    mJoints[i].isr_target_steps    = 0;
    faultLowSinceMs[i]             = 0;
  }

  gReleasedMask = 0;
  applyDriverEnables();

  // Configure Timer5 Channel A (D46 / PL3 / OC5A) for hardware 50 Hz servo PWM (no Servo.h ISR conflict!)
  // Prescaler = 8 -> 2 MHz clock (0.5 us/tick); TOP = ICR5 = 39999 -> 20.000 ms period.
  // COM5B/COM5C remain 0 so D45 (buzzer) and D44 (TCA_RST) stay pure digitalWrite GPIO.
  pinMode(GRIPPER_PIN, OUTPUT);
  noInterrupts();
  TCCR5A = 0;
  TCCR5B = 0;
  TCNT5  = 0;
  ICR5   = 39999U;
  OCR5A  = (uint16_t)(GRIPPER_CLOSED_US * 2U);
  TCCR5A = (1 << COM5A1) | (1 << WGM51);
  TCCR5B = (1 << WGM53) | (1 << WGM52) | (1 << CS51);
  interrupts();

  // Configure Timer1 CTC @ 10 kHz (16 MHz / 8 / 200 = 10000 Hz)
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  OCR1A  = 199;
  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11);
  TIMSK1 |= (1 << OCIE1A);
  interrupts();

  lastVelUpdateMs = millis();
  lastCorrMs      = lastVelUpdateMs;

  // Boot ready with firmware-owned hardware/movement configs if encoders sync cleanly
  resetEncoderTurnTracking(gStates);
  if (syncAllFromEncoders() && gValidMask == 0x3FU) {
    gState = STATE_IDLE;
  }
}

static void haltAllSteppersImmediate() {
  noInterrupts();
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    mJoints[i].isr_rate_fp         = 0;
    mJoints[i].current_vel_steps_s = 0.0f;
    mJoints[i].target_vel_steps_s  = 0.0f;
    mJoints[i].target_steps        = gStates[i].step_count;
    mJoints[i].isr_target_steps    = gStates[i].step_count;
    mJoints[i].isr_use_target      = true;
  }
  interrupts();
}

void triggerFault(FaultCode code, const char* message) {
  haltAllSteppersImmediate();
  calActive = false;
  bool changed = (gState != STATE_FAULT || gFault != code);
  gState = STATE_FAULT;
  gFault = code;
  if (changed) {
    sendStatusMessage(message);
  }
}

void stopAllMotion(bool enterStoppedState) {
  haltAllSteppersImmediate();
  calActive = false;
  if (enterStoppedState && gState != STATE_FAULT && gState != STATE_BOOT) {
    gState = STATE_STOPPED;
    sendStatusMessage();
  }
}

bool hasActiveDriverFault() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (FAULT_PINS[i] == 0) continue;
    if (gReleasedMask & (1U << i)) continue;
    if (digitalRead(FAULT_PINS[i]) == LOW) {
      return true;
    }
  }
  return false;
}

bool isCalibrationActive() {
  return calActive;
}

bool areAllJointsConfigured() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (!gConfigs[i].is_configured) return false;
  }
  return true;
}

bool syncAllFromEncoders() {
  bool ok = updateAllEncoders(gConfigs, gStates);
  uint8_t newValid = 0;

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (!gConfigs[i].is_configured || !gStates[i].encoder_ok) continue;
    float ang = gStates[i].encoder_deg;
    long steps = lroundf(ang * gConfigs[i].steps_per_deg);
    noInterrupts();
    gStates[i].step_count          = steps;
    mJoints[i].target_steps        = steps;
    mJoints[i].isr_target_steps    = steps;
    mJoints[i].isr_use_target      = true;
    mJoints[i].isr_rate_fp         = 0;
    mJoints[i].current_vel_steps_s = 0.0f;
    interrupts();
    gStates[i].planned_deg = ang;
    if (ang >= gConfigs[i].min_deg && ang <= gConfigs[i].max_deg) {
      newValid |= (uint8_t)(1U << i);
    }
  }
  gValidMask = newValid;
  return ok;
}

static bool preflightMotionChecks(ErrorCode &errOut) {
  if (gState == STATE_BOOT) {
    errOut = ERR_NOT_CONFIGURED;
    return false;
  }
  if (gState == STATE_FAULT) {
    errOut = ERR_FAULTED;
    return false;
  }
  if (calActive) {
    errOut = ERR_BUSY;
    return false;
  }
  if (gValidMask != 0x3FU) {
    errOut = ERR_NOT_VALID;
    return false;
  }
  if (gReleasedMask != 0) {
    errOut = ERR_JOINT_RELEASED;
    return false;
  }
  return true;
}

static void programJointMoveTarget(uint8_t idx, float targetDeg, float velDegS) {
  long tSteps = lroundf(targetDeg * gConfigs[idx].steps_per_deg);
  float maxV  = velDegS * gConfigs[idx].steps_per_deg;
  float acc   = gConfigs[idx].amax_deg_s2 * gConfigs[idx].steps_per_deg;

  noInterrupts();
  mJoints[idx].target_steps     = tSteps;
  mJoints[idx].isr_target_steps = tSteps;
  mJoints[idx].isr_use_target   = true;
  mJoints[idx].max_vel_steps_s  = maxV;
  mJoints[idx].accel_steps_s2   = acc;
  interrupts();
}

static bool startMoveInternal(
    uint16_t seq, const float targetDeg[NUM_JOINTS], float leadSpeedDegS,
    SystemState targetState, ErrorCode &errOut) {
  if (!preflightMotionChecks(errOut)) return false;

  float deltaDeg[NUM_JOINTS];
  float maxDelta = 0.0f;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (targetDeg[i] < gConfigs[i].min_deg || targetDeg[i] > gConfigs[i].max_deg) {
      errOut = ERR_OUT_OF_RANGE;
      return false;
    }
    noInterrupts();
    long curSteps = gStates[i].step_count;
    interrupts();
    float curDeg = (float)curSteps / gConfigs[i].steps_per_deg;
    deltaDeg[i]  = fabsf(targetDeg[i] - curDeg);
    if (deltaDeg[i] > maxDelta) maxDelta = deltaDeg[i];
  }

  if (maxDelta < 0.001f) {
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      programJointMoveTarget(i, targetDeg[i], leadSpeedDegS);
    }
    activeMoveSeq = seq;
    bool changed = (gState != targetState);
    gState = targetState;
    if (changed) sendStatusMessage();
    return true;
  }

  float leadT = maxDelta / (leadSpeedDegS * gSpeedScale);
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    float effMax = gConfigs[i].vmax_deg_s * gSpeedScale;
    float tReq   = deltaDeg[i] / effMax;
    if (tReq > leadT) leadT = tReq;
  }

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    float v = (deltaDeg[i] > 0.0f && leadT > 0.0f) ? (deltaDeg[i] / leadT) : gConfigs[i].vmax_deg_s;
    programJointMoveTarget(i, targetDeg[i], v);
  }

  activeMoveSeq = seq;
  bool changed = (gState != targetState);
  gState = targetState;
  if (changed) sendStatusMessage();
  return true;
}

bool startMove(uint16_t seq, const float targetDeg[NUM_JOINTS], float leadSpeedDegS, ErrorCode &errOut) {
  return startMoveInternal(seq, targetDeg, leadSpeedDegS, STATE_MOVING, errOut);
}

bool startJog(uint8_t jointIdx, float velDegS, ErrorCode &errOut) {
  if (jointIdx >= NUM_JOINTS) { errOut = ERR_BAD_VALUE; return false; }
  if (!preflightMotionChecks(errOut)) return false;

  float maxAllowed = gConfigs[jointIdx].vmax_deg_s;
  if (fabsf(velDegS) > maxAllowed) {
    errOut = ERR_OUT_OF_RANGE;
    return false;
  }

  float velSteps = velDegS * gSpeedScale * gConfigs[jointIdx].steps_per_deg;
  float accSteps = gConfigs[jointIdx].amax_deg_s2 * gConfigs[jointIdx].steps_per_deg;

  noInterrupts();
  mJoints[jointIdx].isr_use_target     = false;
  mJoints[jointIdx].target_vel_steps_s = velSteps;
  mJoints[jointIdx].accel_steps_s2     = accSteps;
  mJoints[jointIdx].last_jog_ms        = millis();
  mJoints[jointIdx].limit_evt_sent     = false;
  interrupts();

  bool changed = (gState != STATE_JOGGING);
  gState = STATE_JOGGING;
  if (changed) sendStatusMessage();
  return true;
}

bool startHome(uint16_t seq, uint8_t jointId, ErrorCode &errOut) {
  if (!preflightMotionChecks(errOut)) return false;

  float targets[NUM_JOINTS];
  float maxDelta = 0.0f;
  float leadSpeed = 15.0f;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    noInterrupts();
    long curSteps = gStates[i].step_count;
    interrupts();
    float curDeg = (float)curSteps / gConfigs[i].steps_per_deg;
    targets[i] = (jointId == 0 || jointId == (uint8_t)(i + 1)) ? 0.0f : curDeg;
    if (targets[i] < gConfigs[i].min_deg || targets[i] > gConfigs[i].max_deg) {
      errOut = ERR_OUT_OF_RANGE;
      return false;
    }
    float d = fabsf(targets[i] - curDeg);
    if (d > maxDelta) {
      maxDelta = d;
      leadSpeed = gConfigs[i].vmax_deg_s * 0.30f;
    }
  }
  if (leadSpeed < 1.0f) leadSpeed = 1.0f;

  return startMoveInternal(seq, targets, leadSpeed, STATE_HOMING, errOut);
}

bool startStepRaw(uint8_t jointIdx, long steps, ErrorCode &errOut) {
  if (jointIdx >= NUM_JOINTS) { errOut = ERR_BAD_VALUE; return false; }
  if (calActive) { errOut = ERR_BUSY; return false; }
  if (gReleasedMask & (1U << jointIdx)) { errOut = ERR_JOINT_RELEASED; return false; }
  if (steps == 0 || labs(steps) > 4000L) { errOut = ERR_CAL_LIMIT; return false; }

  float beforeDeg = 0.0f;
  calEncBeforeOk    = readRawEncoderDeg(jointIdx, beforeDeg);
  calEncBefore      = beforeDeg;
  calJointIdx       = jointIdx;
  calStepsRequested = steps;
  calActive         = true;

  float spd = (gConfigs[jointIdx].is_configured) ? gConfigs[jointIdx].steps_per_deg : 88.8889f;
  noInterrupts();
  long curSteps = gStates[jointIdx].step_count;
  mJoints[jointIdx].target_steps     = curSteps + steps;
  mJoints[jointIdx].isr_target_steps = curSteps + steps;
  mJoints[jointIdx].isr_use_target   = true;
  mJoints[jointIdx].max_vel_steps_s  = 15.0f * spd;
  mJoints[jointIdx].accel_steps_s2   = 100.0f * spd;
  interrupts();

  return true;
}

void releaseJoints(uint8_t jointId) {
  haltAllSteppersImmediate();
  calActive = false;
  if (jointId == 0) {
    gReleasedMask = 0x3FU;
  } else if (jointId == 2) {
    gReleasedMask |= (1U << 1);
  } else if (jointId <= NUM_JOINTS) {
    gReleasedMask |= 0x3DU;
  }
  applyDriverEnables();
  sendStatusMessage();
}

bool engageJoints(uint8_t jointId, ErrorCode &errOut) {
  if (gState == STATE_MOVING || gState == STATE_JOGGING || gState == STATE_HOMING || calActive) {
    errOut = ERR_BUSY;
    return false;
  }
  updateAllEncoders(gConfigs, gStates);

  uint8_t groupMask = 0;
  if (jointId == 0) {
    groupMask = 0x3FU;
  } else if (jointId == 2) {
    groupMask = (1U << 1);
  } else if (jointId <= NUM_JOINTS) {
    groupMask = 0x3DU;
  } else {
    errOut = ERR_BAD_VALUE;
    return false;
  }

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (!(groupMask & (1U << i))) continue;
    if (!gConfigs[i].is_configured || !gStates[i].encoder_ok) {
      errOut = ERR_ENCODER_FAIL;
      return false;
    }
    if (gStates[i].encoder_deg < gConfigs[i].min_deg || gStates[i].encoder_deg > gConfigs[i].max_deg) {
      errOut = ERR_OUT_OF_RANGE;
      return false;
    }
  }

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (!(groupMask & (1U << i))) continue;
    long steps = lroundf(gStates[i].encoder_deg * gConfigs[i].steps_per_deg);
    noInterrupts();
    gStates[i].step_count       = steps;
    mJoints[i].target_steps     = steps;
    mJoints[i].isr_target_steps = steps;
    mJoints[i].isr_use_target   = true;
    interrupts();
    gStates[i].planned_deg = gStates[i].encoder_deg;
    gValidMask |= (uint8_t)(1U << i);
  }

  gReleasedMask &= (uint8_t)(~groupMask);
  applyDriverEnables();
  sendStatusMessage();
  return true;
}

void setGripper(int percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  long us = map((long)percent, 0L, 100L, (long)GRIPPER_CLOSED_US, (long)GRIPPER_OPEN_US);
  if (us < 500L) us = 500L;
  if (us > 2500L) us = 2500L;
  uint16_t ticks = (uint16_t)(us * 2L); // 2 MHz Timer5 -> 0.5 us/tick
  noInterrupts();
  OCR5A = ticks;
  interrupts();
}

void setSpeedScale(float scale) {
  if (scale < 0.01f) scale = 0.01f;
  if (scale > 1.0f) scale = 1.0f;
  gSpeedScale = scale;
}

static void applyIsrRateAndDir(uint8_t idx, float signedVelStepsS) {
  float mag = fabsf(signedVelStepsS);
  if (mag <= 0.0f) {
    // Stop stepping without toggling DIR pin
    noInterrupts();
    mJoints[idx].isr_rate_fp = 0;
    interrupts();
    return;
  }

  int8_t newDir = (signedVelStepsS > 0.0f) ? 1 : -1;
  if (mag > STEP_ISR_FREQ_HZ) mag = STEP_ISR_FREQ_HZ;
  int32_t rateFp = (int32_t)((mag / STEP_ISR_FREQ_HZ) * 65536.0f);
  if (rateFp < 1L) rateFp = 1L;

  bool pinFlipped = setDriverDir(idx, newDir);
  if (pinFlipped || mJoints[idx].isr_dir != newDir) {
    noInterrupts();
    mJoints[idx].isr_rate_fp = 0;
    mJoints[idx].isr_dir     = newDir;
    interrupts();
    delayMicroseconds(TB6600_DIR_SETUP_US);
  }

  noInterrupts();
  mJoints[idx].isr_rate_fp = rateFp;
  interrupts();
}

static void stepJointTowardTarget(uint8_t i, float maxV, float acc, float dtS, bool &reachedOut) {
  noInterrupts();
  long curSteps = gStates[i].step_count;
  long tgtSteps = mJoints[i].target_steps;
  interrupts();
  long rem = tgtSteps - curSteps;
  if (rem == 0) {
    mJoints[i].current_vel_steps_s = 0.0f;
    applyIsrRateAndDir(i, 0.0f);
    reachedOut = true;
    return;
  }
  reachedOut = false;

  float dir = (rem > 0) ? 1.0f : -1.0f;
  float dist = (float)labs(rem);
  float vStop = sqrtf(2.0f * acc * dist);
  float vWant = (vStop < maxV) ? vStop : maxV;
  if (vWant < 2.0f) vWant = 2.0f;
  float targetV = dir * vWant;

  float dv = targetV - mJoints[i].current_vel_steps_s;
  float maxDv = acc * dtS;
  if (fabsf(dv) <= maxDv) {
    mJoints[i].current_vel_steps_s = targetV;
  } else {
    mJoints[i].current_vel_steps_s += (dv > 0.0f ? maxDv : -maxDv);
  }

  // Clamp deceleration speed to vStop so motor cannot overshoot target
  if (fabsf(mJoints[i].current_vel_steps_s) > vStop &&
      ((mJoints[i].current_vel_steps_s > 0.0f && rem > 0) ||
       (mJoints[i].current_vel_steps_s < 0.0f && rem < 0))) {
    mJoints[i].current_vel_steps_s = dir * vStop;
  }

  applyIsrRateAndDir(i, mJoints[i].current_vel_steps_s);
}

void updateMotion(uint32_t nowMs) {
  float dtS = (float)(nowMs - lastVelUpdateMs) * 0.001f;
  if (dtS <= 0.0f) return;
  if (dtS > 0.05f) dtS = 0.05f;
  lastVelUpdateMs = nowMs;

  // 1. Update planned_deg & check DRV8825 hardware ~FAULT pins (debounced)
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (gConfigs[i].is_configured && gConfigs[i].steps_per_deg > 0.0f) {
      noInterrupts();
      long tgtOrCur = (gState == STATE_IDLE) ? mJoints[i].target_steps : gStates[i].step_count;
      interrupts();
      gStates[i].planned_deg = (float)tgtOrCur / gConfigs[i].steps_per_deg;
    }

    if (FAULT_PINS[i] != 0 && !(gReleasedMask & (1U << i)) && gState != STATE_FAULT) {
      if (digitalRead(FAULT_PINS[i]) == LOW) {
        if (faultLowSinceMs[i] == 0) {
          faultLowSinceMs[i] = nowMs;
        } else if ((nowMs - faultLowSinceMs[i]) >= FAULT_DEBOUNCE_MS) {
          char msg[24];
          snprintf(msg, sizeof(msg), "drv fault j%u", (unsigned)(i + 1));
          triggerFault(FAULT_DRIVER_FAULT, msg);
          return;
        }
      } else {
        faultLowSinceMs[i] = 0;
      }
    }
  }

  if (gState == STATE_FAULT) return;

  // 2. Active STEP_RAW calibration (allowed in BOOT, IDLE, STOPPED)
  if (calActive) {
    uint8_t i = calJointIdx;
    bool reached = false;
    stepJointTowardTarget(i, mJoints[i].max_vel_steps_s, mJoints[i].accel_steps_s2, dtS, reached);
    if (reached) {
      float afterDeg = 0.0f;
      bool afterOk = readRawEncoderDeg(i, afterDeg);
      calActive = false;
      sendCalResult((uint8_t)(i + 1), calStepsRequested, calEncBeforeOk, calEncBefore, afterOk, afterDeg);
    }
    return;
  }

  if (gState == STATE_BOOT) return;

  // 3. Jog velocity profiling + 250 ms refresh expiry + soft limits
  if (gState == STATE_JOGGING) {
    bool anyMoving = false;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      if ((nowMs - mJoints[i].last_jog_ms) > JOG_TIMEOUT_MS) {
        mJoints[i].target_vel_steps_s = 0.0f;
      }

      float curDeg = gStates[i].planned_deg;
      if ((mJoints[i].target_vel_steps_s > 0.0f && curDeg >= gConfigs[i].max_deg) ||
          (mJoints[i].target_vel_steps_s < 0.0f && curDeg <= gConfigs[i].min_deg)) {
        mJoints[i].target_vel_steps_s = 0.0f;
        if (!mJoints[i].limit_evt_sent) {
          mJoints[i].limit_evt_sent = true;
          sendEvtLimit((uint8_t)(i + 1));
        }
      }

      float dv = mJoints[i].target_vel_steps_s - mJoints[i].current_vel_steps_s;
      float maxDv = mJoints[i].accel_steps_s2 * dtS;
      if (fabsf(dv) <= maxDv) {
        mJoints[i].current_vel_steps_s = mJoints[i].target_vel_steps_s;
      } else {
        mJoints[i].current_vel_steps_s += (dv > 0.0f ? maxDv : -maxDv);
      }

      if (fabsf(mJoints[i].current_vel_steps_s) < 1.0f && mJoints[i].target_vel_steps_s == 0.0f) {
        mJoints[i].current_vel_steps_s = 0.0f;
      } else {
        anyMoving = true;
      }
      applyIsrRateAndDir(i, mJoints[i].current_vel_steps_s);
    }
    if (!anyMoving) {
      noInterrupts();
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        mJoints[i].target_steps     = gStates[i].step_count;
        mJoints[i].isr_target_steps = gStates[i].step_count;
        mJoints[i].isr_use_target   = true;
      }
      interrupts();
      gState = STATE_IDLE;
      sendStatusMessage();
    }
  }

  // 4. Coordinated MOVE / HOME profiling
  if (gState == STATE_MOVING || gState == STATE_HOMING) {
    bool allReached = true;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      bool jReached = false;
      stepJointTowardTarget(i, mJoints[i].max_vel_steps_s, mJoints[i].accel_steps_s2, dtS, jReached);
      if (!jReached) allReached = false;
    }

    if (allReached) {
      uint16_t finishedSeq = activeMoveSeq;
      activeMoveSeq = 0;
      gState = STATE_IDLE;
      sendDoneMessage(finishedSeq);
      sendStatusMessage();
    }
  }

  // 5. Execute any pending closed-loop deadband correction steps while in STATE_IDLE
  if (gState == STATE_IDLE && gReleasedMask == 0) {
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      if (!gConfigs[i].is_configured) continue;
      bool reached = false;
      float corrV = gConfigs[i].vmax_deg_s * 0.20f * gConfigs[i].steps_per_deg;
      float corrA = gConfigs[i].amax_deg_s2 * gConfigs[i].steps_per_deg;
      stepJointTowardTarget(i, corrV, corrA, dtS, reached);
    }
  }

  // 6. Proportional deadband position correction & lost-step guard (10 Hz)
  if ((nowMs - lastCorrMs) >= CORR_INTERVAL_MS && gValidMask == 0x3FU && gReleasedMask == 0) {
    lastCorrMs = nowMs;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      if (!gConfigs[i].is_configured || !gStates[i].encoder_ok) continue;
      float errDeg = gStates[i].planned_deg - gStates[i].encoder_deg;
      if (fabsf(errDeg) > LOST_STEPS_FAULT_DEG) {
        long slipSteps = lroundf(fabsf(errDeg) * gConfigs[i].steps_per_deg);
        accumulateLostSteps(gStates[i].lost_steps, slipSteps);
        sendLossMessage(false);
        char msg[24];
        snprintf(msg, sizeof(msg), "lost steps j%u", (unsigned)(i + 1));
        triggerFault(FAULT_LOST_STEPS, msg);
        return;
      }

      if (gState == STATE_IDLE) {
        long corrSteps = computeCorrectionSteps(
            gStates[i].planned_deg, gStates[i].encoder_deg,
            gConfigs[i].deadband_deg, gConfigs[i].kp,
            gConfigs[i].steps_per_deg, MAX_CORR_PULSES);
        if (corrSteps != 0) {
          accumulateLostSteps(gStates[i].lost_steps, corrSteps);
          noInterrupts();
          // Shift step_count opposite to corrSteps so stepJointTowardTarget drives corrSteps toward target_steps
          if (gStates[i].step_count == mJoints[i].target_steps) {
            gStates[i].step_count -= corrSteps;
          }
          interrupts();
        }
      }
    }
  }
}
