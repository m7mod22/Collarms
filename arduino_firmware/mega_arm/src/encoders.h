// encoders.h - TCA9548A (0x70) + 6x AS5600 (0x36) I2C reader with timeout & D44 reset recovery

#ifndef COLLARMS_ENCODERS_H
#define COLLARMS_ENCODERS_H

#include <Arduino.h>
#include "config.h"
#include "types.h"

void initEncoders();
void recoverI2CBus();
void resetEncoderTurnTracking(JointState states[NUM_JOINTS]);
bool readRawEncoderDeg(uint8_t jointIdx, float &rawDegOut);
bool updateAllEncoders(const JointConfig configs[NUM_JOINTS], JointState states[NUM_JOINTS]);

#endif
