#include "sensor_reader.h"
#include <math.h>

// Direct Software I2C Delay (~200 kHz)
#define I2C_DELAY() delayMicroseconds(2)

SensorReader::SensorReader() : _ctrl_adc_initialized(false), _adc_sample_count(0) {
    for (uint8_t i = 0; i < 6; i++) {
        _data[i].raw_encoder = 0;
        _data[i].unwrapped_counts = 0;
        _data[i].measured_angle = 0.0f;
        _data[i].temperature_c = 25.0f;
        _data[i].current_ma = 0.0f;
        _data[i].encoder_valid = false;
        _data[i].magnet_detected = false;

        _calib[i].zero_offset = 0;
        _calib[i].counts_per_deg = DEFAULT_COUNTS_PER_DEG;
        _calib[i].sign = 1;
        _calib[i].temp_beta = 3950.0f;
        _calib[i].current_scale = 26.4f;

        _prev_raw[i] = 0;
        _adc_temp_acc[i] = 0;
        _adc_curr_acc[i] = 0;
        _ctrl.adc_raw[i] = 512;
    }
    _ctrl.clutch_pressed = false;
    _ctrl.gripper_pressed = false;
    _ctrl.op_pressed = false;
    for (uint8_t b = 0; b < 3; b++) {
        _btn_raw_prev[b] = false;
        _btn_last_change_ms[b] = 0;
    }
}

uint8_t SensorReader::get_sda_pin(uint8_t joint_idx) const {
    const uint8_t sda_pins[6] = {
        PIN_AS5600_SDA_J1,
        PIN_AS5600_SDA_J2,
        PIN_AS5600_SDA_J3,
        PIN_AS5600_SDA_J4,
        PIN_AS5600_SDA_J5,
        PIN_AS5600_SDA_J6
    };
    return sda_pins[joint_idx < 6 ? joint_idx : 0];
}

void SensorReader::begin() {
    // Configure Delta-pen pushbuttons with internal pull-ups (active LOW)
    pinMode(PIN_CTRL_BTN_CLUTCH, INPUT_PULLUP);
    pinMode(PIN_CTRL_BTN_GRIPPER, INPUT_PULLUP);
    pinMode(PIN_CTRL_BTN_OP, INPUT_PULLUP);

    // Configure SCL as open-drain output (External 4.7k pull-up to 5V)
    pinMode(PIN_AS5600_SCL, OUTPUT);
    digitalWrite(PIN_AS5600_SCL, HIGH);

    // Configure all 6 SDA pins as open-drain outputs (HIGH = input/floating)
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t sda = get_sda_pin(i);
        pinMode(sda, INPUT_PULLUP);
    }

    // Read initial encoder counts for unwrapping baseline
    for (uint8_t i = 0; i < 6; i++) {
        bool ok = false, mag_ok = false;
        uint16_t raw = read_as5600_direct(i, ok, mag_ok);
        _prev_raw[i] = raw;
        _data[i].raw_encoder = raw;
        _data[i].unwrapped_counts = raw;
        _data[i].encoder_valid = ok;
        _data[i].magnet_detected = mag_ok;
    }
}

// ------------------------------------------------------------------------------
// Software I2C Low-Level Bit-Banging (Direct to AS5600, NO TCA9548A needed)
// ------------------------------------------------------------------------------

void SensorReader::i2c_start(uint8_t sda_pin) {
    pinMode(sda_pin, OUTPUT);
    digitalWrite(sda_pin, HIGH);
    digitalWrite(PIN_AS5600_SCL, HIGH);
    I2C_DELAY();
    digitalWrite(sda_pin, LOW);
    I2C_DELAY();
    digitalWrite(PIN_AS5600_SCL, LOW);
    I2C_DELAY();
}

void SensorReader::i2c_stop(uint8_t sda_pin) {
    pinMode(sda_pin, OUTPUT);
    digitalWrite(sda_pin, LOW);
    digitalWrite(PIN_AS5600_SCL, LOW);
    I2C_DELAY();
    digitalWrite(PIN_AS5600_SCL, HIGH);
    I2C_DELAY();
    digitalWrite(sda_pin, HIGH);
    pinMode(sda_pin, INPUT_PULLUP);
    I2C_DELAY();
}

bool SensorReader::i2c_write_byte(uint8_t sda_pin, uint8_t byte) {
    pinMode(sda_pin, OUTPUT);
    for (uint8_t bit = 0; bit < 8; bit++) {
        digitalWrite(sda_pin, (byte & 0x80) ? HIGH : LOW);
        byte <<= 1;
        I2C_DELAY();
        digitalWrite(PIN_AS5600_SCL, HIGH);
        I2C_DELAY();
        digitalWrite(PIN_AS5600_SCL, LOW);
        I2C_DELAY();
    }

    // Read ACK
    pinMode(sda_pin, INPUT_PULLUP);
    I2C_DELAY();
    digitalWrite(PIN_AS5600_SCL, HIGH);
    I2C_DELAY();
    bool ack = (digitalRead(sda_pin) == LOW);
    digitalWrite(PIN_AS5600_SCL, LOW);
    I2C_DELAY();
    return ack;
}

uint8_t SensorReader::i2c_read_byte(uint8_t sda_pin, bool ack) {
    uint8_t byte = 0;
    pinMode(sda_pin, INPUT_PULLUP);

    for (uint8_t bit = 0; bit < 8; bit++) {
        byte <<= 1;
        digitalWrite(PIN_AS5600_SCL, HIGH);
        I2C_DELAY();
        if (digitalRead(sda_pin) == HIGH) {
            byte |= 0x01;
        }
        digitalWrite(PIN_AS5600_SCL, LOW);
        I2C_DELAY();
    }

    // Send ACK / NACK
    pinMode(sda_pin, OUTPUT);
    digitalWrite(sda_pin, ack ? LOW : HIGH);
    I2C_DELAY();
    digitalWrite(PIN_AS5600_SCL, HIGH);
    I2C_DELAY();
    digitalWrite(PIN_AS5600_SCL, LOW);
    I2C_DELAY();
    pinMode(sda_pin, INPUT_PULLUP);

    return byte;
}

uint16_t SensorReader::read_as5600_direct(uint8_t joint_idx, bool &ok, bool &magnet_ok) {
    ok = false;
    magnet_ok = false;
    uint8_t sda = get_sda_pin(joint_idx);

    // 1. Read STATUS register (0x0B) to verify magnet presence
    i2c_start(sda);
    if (!i2c_write_byte(sda, (I2C_ADDR_AS5600 << 1) | 0)) { // Write mode
        i2c_stop(sda);
        return 0;
    }
    if (!i2c_write_byte(sda, 0x0B)) { // Status register address
        i2c_stop(sda);
        return 0;
    }
    i2c_start(sda); // Repeated start
    if (!i2c_write_byte(sda, (I2C_ADDR_AS5600 << 1) | 1)) { // Read mode
        i2c_stop(sda);
        return 0;
    }
    uint8_t status = i2c_read_byte(sda, false); // NACK on last byte
    i2c_stop(sda);

    magnet_ok = (status & 0x20) != 0; // Bit 5 is MD (Magnet Detected)

    // 2. Read RAW ANGLE (0x0C MSB, 0x0D LSB)
    i2c_start(sda);
    if (!i2c_write_byte(sda, (I2C_ADDR_AS5600 << 1) | 0)) {
        i2c_stop(sda);
        return 0;
    }
    if (!i2c_write_byte(sda, 0x0C)) {
        i2c_stop(sda);
        return 0;
    }
    i2c_start(sda);
    if (!i2c_write_byte(sda, (I2C_ADDR_AS5600 << 1) | 1)) {
        i2c_stop(sda);
        return 0;
    }
    uint8_t msb = i2c_read_byte(sda, true);  // ACK first byte
    uint8_t lsb = i2c_read_byte(sda, false); // NACK second byte
    i2c_stop(sda);

    uint16_t raw = ((uint16_t)(msb & 0x0F) << 8) | lsb;
    ok = true;
    return raw;
}

// ------------------------------------------------------------------------------
// Sensor Acquisition & Processing
// ------------------------------------------------------------------------------

void SensorReader::read_all_encoders() {
    for (uint8_t i = 0; i < 6; i++) {
        bool ok = false, mag_ok = false;
        uint16_t raw = read_as5600_direct(i, ok, mag_ok);
        _data[i].encoder_valid = ok;
        _data[i].magnet_detected = mag_ok;

        if (ok) {
            _data[i].raw_encoder = raw;

            // Continuous unwrapping across 4095 <-> 0 rollover boundary
            int32_t diff = (int32_t)raw - (int32_t)_prev_raw[i];
            if (diff > 2048) {
                diff -= 4096;
            } else if (diff < -2048) {
                diff += 4096;
            }
            _data[i].unwrapped_counts += diff;
            _prev_raw[i] = raw;

            // Angle in degrees relative to zero offset
            float delta_counts = (float)(_data[i].unwrapped_counts - _calib[i].zero_offset);
            float scale = _calib[i].counts_per_deg > 0.001f ? _calib[i].counts_per_deg : DEFAULT_COUNTS_PER_DEG;
            _data[i].measured_angle = (delta_counts / scale) * (float)_calib[i].sign;
        }
    }
}

void SensorReader::read_all_environment() {
    const uint8_t therm_pins[6] = {PIN_THERM_J1, PIN_THERM_J2, PIN_THERM_J3, PIN_THERM_J4, PIN_THERM_J5, PIN_THERM_J6};
#if ENABLE_ONBOARD_ANALOG_CURRENT
    const uint8_t curr_pins[6]  = {PIN_CURRENT_J1, PIN_CURRENT_J2, PIN_CURRENT_J3, PIN_CURRENT_J4, PIN_CURRENT_J5, PIN_CURRENT_J6};
#endif

    for (uint8_t i = 0; i < 6; i++) {
        _adc_temp_acc[i] += analogRead(therm_pins[i]);
#if ENABLE_ONBOARD_ANALOG_CURRENT
        _adc_curr_acc[i] += analogRead(curr_pins[i]);
#endif
    }
    _adc_sample_count++;

    // Compute moving average every 8 readings
    if (_adc_sample_count >= 8) {
        for (uint8_t i = 0; i < 6; i++) {
            uint16_t avg_temp_adc = _adc_temp_acc[i] / _adc_sample_count;
            _data[i].temperature_c = adc_to_temperature(avg_temp_adc, _calib[i]);

#if ENABLE_ONBOARD_ANALOG_CURRENT
            uint16_t avg_curr_adc = _adc_curr_acc[i] / _adc_sample_count;
            _data[i].current_ma    = adc_to_current(avg_curr_adc, _calib[i]);
#else
            // Current telemetry is routed via external STM32 UART bridge
            _data[i].current_ma    = 0.0f;
#endif

            _adc_temp_acc[i] = 0;
            _adc_curr_acc[i] = 0;
        }
        _adc_sample_count = 0;
    }
}

void SensorReader::read_delta_controller() {
    const uint8_t ctrl_adc_pins[6] = {
        PIN_CTRL_DELTA_1,
        PIN_CTRL_DELTA_2,
        PIN_CTRL_DELTA_3,
        PIN_CTRL_PITCH,
        PIN_CTRL_ROLL,
        PIN_CTRL_SCALE_POT
    };

    for (uint8_t i = 0; i < 6; i++) {
        uint16_t sample = (uint16_t)analogRead(ctrl_adc_pins[i]);
        if (!_ctrl_adc_initialized) {
            _ctrl.adc_raw[i] = sample;
        } else {
            // Light 3:1 EMA smoothing to suppress pot wiper noise at 50 Hz
            _ctrl.adc_raw[i] = (uint16_t)(((uint32_t)_ctrl.adc_raw[i] * 3UL + (uint32_t)sample) / 4UL);
        }
    }
    _ctrl_adc_initialized = true;

    const uint8_t btn_pins[3] = {PIN_CTRL_BTN_CLUTCH, PIN_CTRL_BTN_GRIPPER, PIN_CTRL_BTN_OP};
    bool* btn_targets[3] = {&_ctrl.clutch_pressed, &_ctrl.gripper_pressed, &_ctrl.op_pressed};
    uint32_t now_ms = millis();

    for (uint8_t b = 0; b < 3; b++) {
        bool raw_pressed = (digitalRead(btn_pins[b]) == LOW);
        if (raw_pressed != _btn_raw_prev[b]) {
            _btn_raw_prev[b] = raw_pressed;
            _btn_last_change_ms[b] = now_ms;
        } else if ((now_ms - _btn_last_change_ms[b]) >= 20UL) {
            *btn_targets[b] = raw_pressed;
        }
    }
}

float SensorReader::adc_to_temperature(uint16_t adc_val, const JointCalibration& cal) {
    if (adc_val <= 10 || adc_val >= 1015) return 25.0f;
    float r_ntc = 10000.0f * ((1023.0f / (float)adc_val) - 1.0f);
    float steinhart = r_ntc / 10000.0f;
    steinhart = log(steinhart);
    steinhart /= (cal.temp_beta > 100.0f ? cal.temp_beta : 3950.0f);
    steinhart += 1.0f / (25.0f + 273.15f);
    steinhart = 1.0f / steinhart;
    return steinhart - 273.15f;
}

float SensorReader::adc_to_current(uint16_t adc_val, const JointCalibration& cal) {
    int16_t delta = (int16_t)adc_val - 512;
    float current_ma = (float)abs(delta) * (cal.current_scale > 0.1f ? cal.current_scale : 26.4f);
    return current_ma;
}

const JointSensorData& SensorReader::get_joint_data(uint8_t joint_idx) const {
    return _data[joint_idx < 6 ? joint_idx : 0];
}

const DeltaControllerData& SensorReader::get_delta_controller_data() const {
    return _ctrl;
}

void SensorReader::set_calibration(uint8_t joint_idx, const JointCalibration& calib) {
    if (joint_idx < 6) {
        _calib[joint_idx] = calib;
    }
}

void SensorReader::zero_encoder(uint8_t joint_idx) {
    if (joint_idx < 6) {
        _calib[joint_idx].zero_offset = _data[joint_idx].unwrapped_counts;
        _data[joint_idx].measured_angle = 0.0f;
    }
}
