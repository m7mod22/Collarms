#pragma once

#include <Arduino.h>

// ==============================================================================
// HARDWARE PIN DEFINITIONS FOR ARDUINO MEGA 2560 (COLLARMS 6-DOF ARM)
// ==============================================================================

// Shared Stepper Driver Enable (Active LOW: LOW = Drivers Enabled, HIGH = Disabled)
// Routed through physical Emergency Stop switch for hardware interlock.
#define PIN_DRV_ENABLE      38

// DRV8825 STEP & DIRECTION PINS (6 Stepper Motors)
// Pin mapping selected for direct port manipulation and timer ISR compatibility.
#define PIN_J1_STEP         2
#define PIN_J1_DIR          3
#define PIN_J2_STEP         4
#define PIN_J2_DIR          5
#define PIN_J3_STEP         6
#define PIN_J3_DIR          7
#define PIN_J4_STEP         8
#define PIN_J4_DIR          9
#define PIN_J5_STEP         10
#define PIN_J5_DIR          11
#define PIN_J6_STEP         12
#define PIN_J6_DIR          13

// DRV8825 nFAULT INPUT PINS (Active LOW from drivers on over-temp/over-current)
#define PIN_J1_FAULT        22
#define PIN_J2_FAULT        23
#define PIN_J3_FAULT        24
#define PIN_J4_FAULT        25
#define PIN_J5_FAULT        26
#define PIN_J6_FAULT        27

// ANALOG SENSOR INPUTS (Arduino Mega 16-channel ADC: A0 - A15)
// NTC Thermistors (10k NTC with 10k divider to 5V)
#define PIN_THERM_J1        A0
#define PIN_THERM_J2        A1
#define PIN_THERM_J3        A2
#define PIN_THERM_J4        A3
#define PIN_THERM_J5        A4
#define PIN_THERM_J6        A5

// Current sensing was offloaded to an external STM32 board over UART,
// freeing A6 - A15 on the Mega 2560 for the handheld Delta controller.
#define ENABLE_ONBOARD_ANALOG_CURRENT 0

// DELTA-PEN TELEOP CONTROLLER INPUTS (Arduino Mega A6 - A11 & Digital 46 - 48)
// 5 resistive encoders + 1 linear scale potentiometer slider
#define PIN_CTRL_DELTA_1    A6
#define PIN_CTRL_DELTA_2    A7
#define PIN_CTRL_DELTA_3    A8
#define PIN_CTRL_PITCH      A9
#define PIN_CTRL_ROLL       A10
#define PIN_CTRL_SCALE_POT  A11

// 3 pen pushbuttons wired active-LOW with internal pull-ups (INPUT_PULLUP)
#define PIN_CTRL_BTN_CLUTCH   46
#define PIN_CTRL_BTN_GRIPPER  47
#define PIN_CTRL_BTN_OP       48

// END EFFECTOR GRIPPER SERVO / PWM
#define PIN_GRIPPER_PWM     44

// AS5600 DIRECT PIN DEFINITIONS (NO TCA9548A MULTIPLEXER REQUIRED)
// Shared SCL clock line for all 6 magnetic encoders
#define PIN_AS5600_SCL      28

// Dedicated SDA data lines per joint (completely avoids address collision)
#define PIN_AS5600_SDA_J1   30
#define PIN_AS5600_SDA_J2   31
#define PIN_AS5600_SDA_J3   32
#define PIN_AS5600_SDA_J4   33
#define PIN_AS5600_SDA_J5   34
#define PIN_AS5600_SDA_J6   35

#define I2C_ADDR_AS5600     0x36  // AS5600 12-bit magnetic rotary encoder

// COMMUNICATIONS
#define SERIAL_BAUD_RATE    250000

// TIMING & SAMPLING RATES
#define TELEMETRY_ENC_HZ    50    // 50 Hz joint angle telemetry (20 ms interval)
#define TELEMETRY_CTRL_HZ   50    // 50 Hz Delta controller telemetry (20 ms interval)
#define TELEMETRY_ENV_HZ    10    // 10 Hz temperature & current telemetry (100 ms interval)
#define WATCHDOG_TIMEOUT_MS 150   // Decelerate and hold if host PING is missed > 150 ms
#define SETTLING_TIME_MS    150   // Milliseconds to wait after steps finish before deadband check

// DEFAULT CALIBRATION CONSTANTS (Overwritten at connect via CONFIG command)
#define DEFAULT_COUNTS_PER_DEG   11.377778f  // 4096 / 360.0
#define DEFAULT_STEPS_PER_DEG    44.444444f  // (200 * 16 * 4) / 360.0
#define DEFAULT_DEADBAND_DEG     0.5f        // Allowed settling error
#define DEFAULT_LOST_STEPS_DEG   3.0f        // Dynamic following error fault threshold
