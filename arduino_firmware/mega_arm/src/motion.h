// motion.h - Coordinated Timer1 DDA stepper engine, DRV8825/TB6600 control, and Timer5 HW PWM gripper

#ifndef COLLARMS_MOTION_H
#define COLLARMS_MOTION_H

#include <Arduino.h>
#include "config.h"
#include "types.h"

extern SystemState gState;
extern FaultCode   gFault;
extern uint8_t     gValidMask;
extern uint8_t     gReleasedMask;
extern JointConfig gConfigs[NUM_JOINTS];
extern JointState  gStates[NUM_JOINTS];

void initMotion();
void updateMotion(uint32_t nowMs);

bool startMove(uint16_t seq, const float targetDeg[NUM_JOINTS], float leadSpeedDegS, ErrorCode &errOut);
bool startJog(uint8_t jointIdx, float velDegS, ErrorCode &errOut);
bool startHome(uint16_t seq, uint8_t jointId, ErrorCode &errOut);
bool startStepRaw(uint8_t jointIdx, long steps, ErrorCode &errOut);

void stopAllMotion(bool enterStoppedState);
void releaseJoints(uint8_t jointId);
bool engageJoints(uint8_t jointId, ErrorCode &errOut);

void setGripper(int percent);
void setSpeedScale(float scale);
bool syncAllFromEncoders();
bool hasActiveDriverFault();
bool isCalibrationActive();
bool areAllJointsConfigured();
void triggerFault(FaultCode code, const char* message);

#endif
