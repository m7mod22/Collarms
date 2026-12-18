// stm32_math.h - Shunt ADC -> milliamps conversion for STM32F103C8T6 (0.2R, 3.3V, 12-bit)

#ifndef COLLARMS_STM32_MATH_H
#define COLLARMS_STM32_MATH_H

#include <stdint.h>

#define STM32_VREF_MV      3300L
#define STM32_ADC_MAX      4095L
#define SHUNT_MOHMS        200L   // 0.2 ohm = 200 milliohms (0.2 V/A)

// Convert 12-bit ADC sample to milliamps after subtracting zero-current baseline.
// I(mA) = V_shunt(mV) / R_shunt(ohm) = (delta * 3300 / 4095) / 0.2 = delta * 3300 * 5 / 4095
static inline int32_t shuntAdcToMilliamps(uint16_t adc, uint16_t zeroOffset) {
  if (adc <= zeroOffset) {
    return 0;
  }
  int32_t delta = (int32_t)(adc - zeroOffset);
  return (delta * STM32_VREF_MV * 5L + (STM32_ADC_MAX / 2L)) / STM32_ADC_MAX;
}

#endif
