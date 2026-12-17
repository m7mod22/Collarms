// stm32_config.h - PCB v2 (arm_controller_24v) STM32F103C8T6 Blue Pill pinout & limits

#ifndef COLLARMS_STM32_CONFIG_H
#define COLLARMS_STM32_CONFIG_H

#include <stdint.h>

#define NUM_JOINTS            6
#define STM32_UART_BAUD       115200UL
#define TELEMETRY_INTERVAL_MS 20UL      // 50 Hz `I <c1..c6>*XX` stream to Mega Serial1

// Shunt ADC inputs (PA0..PA5 -> 0.2 ohm 5W low-side shunts via 1k + 100nF RC filters)
// Note: PA9 = USART1_TX (-> 330R -> Mega D19 RX1), PA10 = USART1_RX (<- 1k <- Mega D18 TX1)
static const uint8_t SHUNT_ADC_PINS[NUM_JOINTS] = {PA0, PA1, PA2, PA3, PA4, PA5};

// Hardware overcurrent trip pin (PB12 -> 330R -> Mega D2 INT0)
// Idle HIGH (3.3V), active-LOW on overcurrent latch
#define OC_ALERT_OUT_PIN      PB12
#define LED_STATUS_PIN        PC13      // Blue Pill onboard active-LOW LED

// Default overcurrent thresholds (mA): NEMA 17 = 2600 mA, Joint 2 TB6600 NEMA 23 = 4500 mA
static const int32_t DEFAULT_OCP_THRESH_MA[NUM_JOINTS] = {
  2600, 4500, 2600, 2600, 2600, 2600
};

#define OCP_CONSECUTIVE_HITS  10        // Sustained overcurrent filter (~1 ms at 72 MHz)
#define BOOT_CAL_SAMPLES      64        // Zero-current offset calibration samples at boot
#define BOOT_CAL_MAX_ADC      150U      // Reject hot-reset offset > ~530 mA

#endif
