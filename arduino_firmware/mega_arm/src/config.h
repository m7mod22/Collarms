// config.h - Authoritative PCB v2 (arm_controller_24v) pin map & firmware constants

#ifndef COLLARMS_CONFIG_H
#define COLLARMS_CONFIG_H

#include <stdint.h>

#ifdef ARDUINO
#include <Arduino.h>
#else
// ATmega2560 analog pin numbers for host unit tests
#ifndef A0
#define A0  54
#define A1  55
#define A2  56
#define A3  57
#define A4  58
#define A5  59
#define A8  62
#define A9  63
#define A10 64
#define A11 65
#define A12 66
#define A13 67
#endif
#endif

// Build identity (override with -DARM_ID='B' for Arm B)
#ifndef ARM_ID
#define ARM_ID                 'A'
#endif
#define FW_VERSION             "1.0.0"
#define PROTO_VERSION          2
#define NUM_JOINTS             6

// USB CDC Serial (Mega <-> Ubuntu PC)
#define SERIAL_BAUD            250000UL  // Exact divisor on 16 MHz Mega (UBRR=3)
#define HOST_LINE_MAX          96        // Max incoming command line bytes
#define WIRE_LINE_MAX          128       // Max outgoing line bytes (covers worst-case 12-angle POS)

// STM32F103C8T6 Serial1 Link (Mega <-> Blue Pill)
#define STM32_UART_BAUD        115200UL
#define STM32_STALE_MS         500UL
#define OC_ALERT_PIN           2         // D2 (INT0) <- 330R <- STM32 PB12 (active-LOW trip)
#define OC_BOOT_MASK_MS        350UL     // Ignore OC_ALERT briefly at boot while STM32 initializes

// Timing intervals (milliseconds)
#define DEFAULT_HB_TIMEOUT_MS  150U
#define JOG_TIMEOUT_MS         250U
#define ENC_INTERVAL_MS        10UL      // 100 Hz AS5600 polling
#define ENC_FAIL_CONSECUTIVE   3U        // Require 3 consecutive I2C scan failures during motion
#define SENS_INTERVAL_MS       20UL      // 50 Hz Delta-Pen polling
#define NTC_POLL_INTERVAL_MS   40UL      // 25 Hz NTC polling (exact multiple of SENS_INTERVAL_MS)
#define POS_INTERVAL_MS        20UL      // 50 Hz POS telemetry
#define CTRL_INTERVAL_MS       20UL      // 50 Hz CTRL telemetry
#define ENV_INTERVAL_MS        50UL      // 20 Hz ENV telemetry
#define STATUS_INTERVAL_MS     1000UL    // 1 Hz STATUS heartbeat
#define READY_INTERVAL_MS      1000UL    // 1 Hz READY in BOOT

// Stepper safety & closed-loop correction
#define LOST_STEPS_FAULT_DEG   3.0f      // FAULT 3 if |planned - enc| > 3 deg
#define MAX_CORR_PULSES        20L
#define CORR_INTERVAL_MS       100UL     // 10 Hz max correction rate

// Stepper Driver Pins (PCB v2 arm_controller_24v)
// Joints 1,3,4,5,6 -> on-board DRV8825 (shared D34 ~EN, shared D35..D37 M0..M2)
// Joint 2          -> external TB6600 (D23 PUL+, D29 DIR+, D39 ENA+ with 270R PU to +5V)
static const uint8_t JOINT_STEP_PINS[NUM_JOINTS]  = {22, 23, 24, 25, 26, 27};
static const uint8_t JOINT_DIR_PINS[NUM_JOINTS]   = {28, 29, 30, 31, 32, 33};
static const uint8_t FAULT_PINS[NUM_JOINTS]       = {38, 0, 40, 41, 42, 43}; // 0 = J2 TB6600 has no FAULT pin

#define DRV_EN_PIN             34        // Shared active-LOW ~EN for DRV8825 J1,3,4,5,6 (10k PU)
#define TB2_ENA_PIN            39        // Active-LOW enable for J2 TB6600 ENA+ (270R PU to +5V)
#define DRV_M0_PIN             35        // Shared DRV8825 microstep M0
#define DRV_M1_PIN             36        // Shared DRV8825 microstep M1
#define DRV_M2_PIN             37        // Shared DRV8825 microstep M2

// Default DRV8825 microstepping: 1/16 step (M0=0, M1=0, M2=1)
#define DRV_MICROSTEP_M0       0
#define DRV_MICROSTEP_M1       0
#define DRV_MICROSTEP_M2       1

// Both DRV8825 ~EN (D34) and TB6600 ENA+ (D39 + 270R PU) enable on LOW, disable on HIGH
#define DRIVER_ENABLE_LEVEL    0
#define DRIVER_DISABLE_LEVEL   1

// Stepper pulse timing (Timer1 runs at 10 kHz = 100 us tick; STEP_PULSE_US >= 4 us for TB6600 6N137)
#define STEP_ISR_FREQ_HZ       10000.0f
#define STEP_PULSE_US          4
#define TB6600_DIR_SETUP_US    5
#define FAULT_DEBOUNCE_MS      3U        // Ignore transient DRV8825 ~FAULT glitches < 3 ms

// I2C TCA9548A Multiplexer & AS5600 Magnetic Encoders
#define TCA9548A_ADDR          0x70
#define AS5600_ADDR            0x36
#define AS5600_RAW_ANGLE_REG   0x0C
#define TCA_RST_PIN            44        // Optional hardware ~RESET via JP_TCA_RST (digitalWrite only!)
#define I2C_CLOCK_HZ           400000UL
#define I2C_TIMEOUT_US         3000UL

// NTC B3950 100k Motor Thermistors (A0..A5, 10k 1% pull-up to +5V)
static const uint8_t NTC_PINS[NUM_JOINTS] = {A0, A1, A2, A3, A4, A5};
#define NTC_PULLUP_OHMS        10000.0f
#define NTC_NOMINAL_OHMS       100000.0f
#define NTC_NOMINAL_TEMP_C     25.0f
#define NTC_BETA               3950.0f
#define OVERTEMP_FAULT_C       85.0f
#define NTC_FAULT_CONSECUTIVE  5         // Require 5 consecutive readings > threshold

// Overcurrent thresholds (primary fast trip is STM32 PB12 -> D2)
#define NEMA17_OCP_CAP_MA      2600L     // Matches stm32_config.h J1,3..6 default
#define DEFAULT_OCP_MA         4500L     // Joint 2 TB6600 default

// Delta-Pen Teleop Controller (6 Pots on A8..A13: Delta1..3, Pitch, Roll, Scale; NO Yaw)
static const uint8_t POT_PINS[NUM_JOINTS] = {A8, A9, A10, A11, A12, A13};
// Remap logical order [Delta1, Delta2, Delta3, Pitch, Roll, Scale] -> physical POT_PINS index
static const uint8_t POT_CHANNEL_MAP[NUM_JOINTS] = {0, 1, 2, 3, 4, 5};
#define BTN_CLUTCH_PIN         48        // J_BTNS Pin 1 (INPUT_PULLUP, active-LOW)
#define BTN_GRIP_PIN           49        // J_BTNS Pin 2 (INPUT_PULLUP, active-LOW)
#define BTN_START_PIN          47        // J_BTNS Pin 3 (INPUT_PULLUP, active-LOW)
#define BTN_DEBOUNCE_MS        20UL

// Active Buzzer & MG996R Gripper Servo (Timer5 shares D44/D45/D46 -> NO analogWrite/tone on D44/D45!)
#define BUZZER_PIN             45
#define GRIPPER_PIN            46
#define GRIPPER_CLOSED_US      1000
#define GRIPPER_OPEN_US        2000

#endif
