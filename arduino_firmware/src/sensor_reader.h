#pragma once

#include <Arduino.h>
#include "config.h"

struct JointSensorData {
    uint16_t raw_encoder;      // Raw 12-bit AS5600 reading (0..4095)
    int32_t  unwrapped_counts;  // Continuous count tracking roll-overs
    float    measured_angle;   // Calibrated angle in degrees
    float    temperature_c;    // Motor / driver temperature in degrees C
    float    current_ma;       // Motor phase / bus current in mA
    bool     encoder_valid;    // False if sensor missing or timed out
    bool     magnet_detected;  // AS5600 MD status bit
};

struct JointCalibration {
    int32_t zero_offset;       // Raw count at mechanical zero
    float   counts_per_deg;    // e.g. 11.3778
    int8_t  sign;              // +1 or -1
    float   temp_beta;         // NTC Beta coefficient (e.g. 3950)
    float   current_scale;     // mA per ADC count (e.g. 26.4 for ACS712-05B)
};

struct DeltaControllerData {
    uint16_t adc_raw[6];       // Smoothed 10-bit ADC readings [th1, th2, th3, pitch, roll, scale_pot]
    bool     clutch_pressed;   // True while Clutch button is held
    bool     gripper_pressed;  // True while Gripper button is pressed
    bool     op_pressed;       // True while Start/End Operation button is pressed
};

class SensorReader {
public:
    SensorReader();
    void begin();
    
    // Poll sensors non-blockingly
    void read_all_encoders();
    void read_all_environment();
    void read_delta_controller();

    // Data access
    const JointSensorData& get_joint_data(uint8_t joint_idx) const;
    const DeltaControllerData& get_delta_controller_data() const;
    void set_calibration(uint8_t joint_idx, const JointCalibration& calib);
    void zero_encoder(uint8_t joint_idx);

private:
    JointSensorData     _data[6];
    JointCalibration    _calib[6];
    uint16_t            _prev_raw[6];
    DeltaControllerData _ctrl;
    bool                _ctrl_adc_initialized;
    bool                _btn_raw_prev[3];
    uint32_t            _btn_last_change_ms[3];

    // Analog moving averages (8 samples)
    uint32_t _adc_temp_acc[6];
    uint32_t _adc_curr_acc[6];
    uint8_t  _adc_sample_count;

    // Software I2C Bit-Banging (Direct pin per encoder, NO TCA9548A multiplexer required)
    uint8_t get_sda_pin(uint8_t joint_idx) const;
    void    i2c_start(uint8_t sda_pin);
    void    i2c_stop(uint8_t sda_pin);
    bool    i2c_write_byte(uint8_t sda_pin, uint8_t byte);
    uint8_t i2c_read_byte(uint8_t sda_pin, bool ack);

    uint16_t read_as5600_direct(uint8_t joint_idx, bool &ok, bool &magnet_ok);
    float    adc_to_temperature(uint16_t adc_val, const JointCalibration& cal);
    float    adc_to_current(uint16_t adc_val, const JointCalibration& cal);
};
