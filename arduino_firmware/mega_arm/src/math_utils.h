// math_utils.h - Portable angle wrapping, deadband correction, and NTC Beta math

#ifndef COLLARMS_MATH_UTILS_H
#define COLLARMS_MATH_UTILS_H

#include <math.h>
#include <stdint.h>
#include "config.h"

// Wrap any angle in degrees into [-180.0, 180.0)
static inline float wrapAngleDeg(float deg) {
  float w = fmodf(deg + 180.0f, 360.0f);
  if (w < 0.0f) {
    w += 360.0f;
  }
  w -= 180.0f;
  if (w >= 180.0f) {
    w -= 360.0f;
  }
  return w;
}

// Compute clamped proportional deadband correction pulses (signed) using shortest wrapped error.
// Positive result means encoder lags behind plannedDeg, so +steps are needed to reach plannedDeg.
static inline long computeCorrectionSteps(
    float plannedDeg,
    float encoderDeg,
    float deadbandDeg,
    float kp,
    float stepsPerDeg,
    long maxCorrPulses) {
  float errDeg = wrapAngleDeg(plannedDeg - encoderDeg);
  if (fabsf(errDeg) <= deadbandDeg) {
    return 0L;
  }
  long corr = lroundf(kp * errDeg * stepsPerDeg);
  if (corr > maxCorrPulses) corr = maxCorrPulses;
  if (corr < -maxCorrPulses) corr = -maxCorrPulses;
  return corr;
}

// Convert 10-bit Mega ADC reading (10k pull-up to +5V, 100k B3950 NTC to GND) to Celsius.
// Returns false if ADC indicates a shorted (<=5) or open (>=1018) thermistor.
static inline bool ntcAdcToCelsius(uint16_t adc, float &tempC) {
  if (adc <= 5U || adc >= 1018U) {
    return false;
  }
  float rNtc = NTC_PULLUP_OHMS * ((float)adc / (1023.0f - (float)adc));
  float invT = (1.0f / (NTC_NOMINAL_TEMP_C + 273.15f)) +
               (logf(rNtc / NTC_NOMINAL_OHMS) / NTC_BETA);
  if (invT <= 0.0f) {
    return false;
  }
  tempC = (1.0f / invT) - 273.15f;
  return true;
}

#endif
