// types.h - Shared state, fault, error, and sensor structs for Collarms_Firmware_V1

#ifndef COLLARMS_TYPES_H
#define COLLARMS_TYPES_H

#include <stdint.h>
#include "config.h"

enum SystemState : uint8_t {
  STATE_BOOT = 0,
  STATE_IDLE,
  STATE_MOVING,
  STATE_JOGGING,
  STATE_HOMING,
  STATE_FAULT,
  STATE_STOPPED
};

// Unified FaultCode enum (0..10 match desktop protocol.py, 11 = ENCODER_FAULT)
enum FaultCode : uint8_t {
  FAULT_NONE              = 0,
  FAULT_HEARTBEAT_TIMEOUT = 1,
  FAULT_LIMIT_EXCEEDED    = 2,
  FAULT_LOST_STEPS        = 3,
  FAULT_EMERGENCY_STOP    = 4,
  FAULT_INVALID_COMMAND   = 5,
  FAULT_COMM_ERROR        = 6,
  FAULT_CAL_ERROR         = 7,
  FAULT_DRIVER_FAULT      = 8,
  FAULT_OVERTEMP          = 9,
  FAULT_OVERCURRENT       = 10,
  FAULT_ENCODER_FAULT     = 11
};

enum ErrorCode : uint8_t {
  ERR_SYNTAX         = 10,
  ERR_BAD_VALUE      = 11,
  ERR_UNKNOWN_CMD    = 12,
  ERR_LINE_TOO_LONG  = 13,
  ERR_BAD_CRC        = 20,
  ERR_NOT_CONFIGURED = 21,
  ERR_NOT_VALID      = 22,
  ERR_OUT_OF_RANGE   = 23,
  ERR_BUSY           = 24,
  ERR_FAULTED        = 25,
  ERR_JOINT_RELEASED = 26,
  ERR_ENCODER_FAIL   = 27,
  ERR_CAL_LIMIT      = 28
};

struct JointConfig {
  float   steps_per_deg;
  float   min_deg;
  float   max_deg;
  float   vmax_deg_s;
  float   amax_deg_s2;
  float   enc_offset_deg;
  int8_t  enc_dir;       // 1 or -1
  uint8_t dir_inv;       // 0 or 1
  float   deadband_deg;
  float   kp;
  bool    is_configured;
};

struct JointState {
  volatile long step_count;
  float planned_deg;
  float encoder_deg;       // Multi-turn unwrapped encoder angle (supports >360 deg travel)
  float single_turn_deg;   // Last single-turn wrapped reading in [-180, 180)
  float raw_enc_deg;
  bool  has_prev_turn;
  bool  encoder_ok;
  uint32_t lost_steps;     // Cumulative missed/corrected steps since boot
};

struct EnvState {
  float   temps_c[NUM_JOINTS];
  bool    temp_ok[NUM_JOINTS];
  int32_t currents_ma[NUM_JOINTS];
  bool    current_ok;
  uint32_t last_stm32_ms;
};

struct DeltaCtrlState {
  uint16_t raw_adc[NUM_JOINTS];
  bool     clutch_pressed;
  bool     gripper_pressed;
  bool     op_pressed;
};

#endif
