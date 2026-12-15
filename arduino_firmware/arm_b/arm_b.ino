// ==============================================================================
// COLLARMS DUAL ROBOTIC ARM SYSTEM - ARDUINO MEGA FIRMWARE (ARM B)
// ==============================================================================
// Hardware Features:
// - 6 DRV8825 Stepper Drivers on hardware Timer 1 ISR
// - 6 AS5600 12-bit Absolute Encoders via TCA9548A I2C Multiplexer
// - 6 NTC Thermistors (A0 - A5) + 6 Ammeters (A6 - A11)
// - Hardware E-Stop interlock & DRV8825 nFAULT monitoring
// - 250,000 Baud Serial Protocol with sequence-numbered MoveJ execution
// ==============================================================================

#include "../src/config.h"
#include "../src/sensor_reader.h"
#include "../src/motion_engine.h"
#include "../src/protocol_parser.h"

// System Singletons
SensorReader   sensors;
MotionEngine   engine;
ProtocolParser parser(engine, sensors);

// Telemetry Timing
uint32_t last_pos_telemetry_ms = 0;
uint32_t last_ctrl_telemetry_ms = 0;
uint32_t last_env_telemetry_ms = 0;
uint32_t pos_seq = 0;
uint32_t ctrl_seq = 0;
uint32_t env_seq = 0;

void setup() {
    sensors.begin();
    engine.begin();
    parser.begin();

    Serial.println(F("COLLARMS_FIRMWARE_READY ARM_B V2.0 250000_BAUD"));
}

void loop() {
    uint32_t now_ms = millis();

    // 1. Process incoming ASCII commands non-blockingly
    parser.poll();

    // 2. Read 12-bit magnetic encoders
    sensors.read_all_encoders();

    // 3. Extract angles and update motion engine state machine
    float current_angles[6];
    for (uint8_t i = 0; i < 6; i++) {
        current_angles[i] = sensors.get_joint_data(i).measured_angle;
    }
    engine.update(current_angles);

    // 4. Check for motion completion
    if (engine.has_achieved()) {
        parser.send_achieved(engine.get_active_seq());
        engine.clear_achieved_flag();
    }

    // 5. Watchdog check: Halt motors if host PING is lost > 150 ms
    if (!parser.is_heartbeat_alive() && engine.get_state() == STATE_MOVING) {
        engine.emergency_stop();
        parser.send_fault(0, 0, "HEARTBEAT_TIMEOUT");
    }

    // 6. High-Rate 50 Hz Joint Position Telemetry Stream (every 20 ms)
    if (now_ms - last_pos_telemetry_ms >= (1000 / TELEMETRY_ENC_HZ)) {
        last_pos_telemetry_ms = now_ms;
        parser.send_pos(pos_seq++);
    }

    // 7. High-Rate 50 Hz Delta Controller Telemetry Stream (every 20 ms)
    if (now_ms - last_ctrl_telemetry_ms >= (1000 / TELEMETRY_CTRL_HZ)) {
        last_ctrl_telemetry_ms = now_ms;
        sensors.read_delta_controller();
        parser.send_ctrl(ctrl_seq++);
    }

    // 8. 10 Hz Environmental Telemetry Stream (every 100 ms)
    if (now_ms - last_env_telemetry_ms >= (1000 / TELEMETRY_ENV_HZ)) {
        last_env_telemetry_ms = now_ms;
        sensors.read_all_environment();
        parser.send_env(env_seq++);
    }
}
