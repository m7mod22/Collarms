// sensors.h - NTC B3950 thermistors (A0..A5), Delta-Pen (A8..A13 + D47..D49), Active Buzzer (D45)

#ifndef COLLARMS_SENSORS_H
#define COLLARMS_SENSORS_H

#include <Arduino.h>
#include "config.h"
#include "types.h"

extern EnvState       gEnv;
extern DeltaCtrlState gCtrl;

void initSensors();

// Polls Delta-Pen pots/buttons at 50 Hz and NTC thermistors at 20 Hz.
// Returns 1..6 if any motor exceeds OVERTEMP_FAULT_C for NTC_FAULT_CONSECUTIVE samples, else 0.
uint8_t updateSensors(uint32_t nowMs);

// Non-blocking active buzzer controller (strictly digitalWrite on D45; Timer5 safe).
void triggerBuzzerChirp(uint16_t durationMs = 60);
void updateBuzzer(uint32_t nowMs, SystemState state);

#endif
