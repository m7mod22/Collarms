#include "motion_engine.h"

static MotionEngine* g_engine_instance = nullptr;

// Timer 1 Compare Match A Interrupt Service Routine
ISR(TIMER1_COMPA_vect) {
    if (g_engine_instance) {
        g_engine_instance->isr_step_tick();
    }
}

MotionEngine::MotionEngine()
    : _state(STATE_IDLE),
      _fault(FAULT_NONE),
      _fault_joint(0),
      _active_seq(0),
      _quiet_move(false),
      _achieved_flag(false),
      _settling_start_ms(0),
      _master_steps(0),
      _master_count(0),
      _isr_running(false) {
    g_engine_instance = this;

    for (uint8_t i = 0; i < 6; i++) {
        _current_steps[i] = 0;
        _target_steps[i] = 0;
        _start_steps[i] = 0;
        _step_delta[i] = 0;
        _step_dir[i] = 1;
        _dda_accumulator[i] = 0;

        _params[i].steps_per_deg = DEFAULT_STEPS_PER_DEG;
        _params[i].max_speed_deg_s = 90.0f;
        _params[i].max_accel_deg_s2 = 180.0f;
        _params[i].settling_deadband = DEFAULT_DEADBAND_DEG;
        _params[i].lost_steps_limit = DEFAULT_LOST_STEPS_DEG;
        _params[i].min_limit_deg = -170.0f;
        _params[i].max_limit_deg = 170.0f;
    }
}

void MotionEngine::begin() {
    // Configure Enable pin (Active LOW)
    pinMode(PIN_DRV_ENABLE, OUTPUT);
    digitalWrite(PIN_DRV_ENABLE, LOW); // Enable drivers by default

    // Configure STEP & DIR pins
    const uint8_t step_pins[6] = {PIN_J1_STEP, PIN_J2_STEP, PIN_J3_STEP, PIN_J4_STEP, PIN_J5_STEP, PIN_J6_STEP};
    const uint8_t dir_pins[6]  = {PIN_J1_DIR, PIN_J2_DIR, PIN_J3_DIR, PIN_J4_DIR, PIN_J5_DIR, PIN_J6_DIR};
    const uint8_t fault_pins[6] = {PIN_J1_FAULT, PIN_J2_FAULT, PIN_J3_FAULT, PIN_J4_FAULT, PIN_J5_FAULT, PIN_J6_FAULT};

    for (uint8_t i = 0; i < 6; i++) {
        pinMode(step_pins[i], OUTPUT);
        digitalWrite(step_pins[i], LOW);

        pinMode(dir_pins[i], OUTPUT);
        digitalWrite(dir_pins[i], LOW);

        pinMode(fault_pins[i], INPUT_PULLUP);
    }

    pinMode(PIN_GRIPPER_PWM, OUTPUT);

    setup_timer1();
}

void MotionEngine::setup_timer1() {
    cli();
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1  = 0;

    // CTC Mode (Clear Timer on Compare Match), Prescaler = 8
    // 16 MHz / 8 = 2 MHz timer clock (0.5 us per tick)
    // Default 10 kHz base interrupt frequency: OCR1A = 200 - 1
    OCR1A = 199;
    TCCR1B |= (1 << WGM12);
    TCCR1B |= (1 << CS11); // Prescaler 8
    TIMSK1 |= (1 << OCIE1A);
    sei();
}

void MotionEngine::stop_timer1() {
    _isr_running = false;
}

bool MotionEngine::move_j(uint32_t seq, const float targets_deg[6], const bool mask[6], float speed_pct, bool quiet) {
    if (_state == STATE_FAULT) {
        return false;
    }

    float speed_factor = constrain(speed_pct / 100.0f, 0.05f, 1.0f);

    int32_t delta_steps[6];
    float   durations[6];
    float   max_duration = 0.001f;

    for (uint8_t i = 0; i < 6; i++) {
        if (!mask[i]) {
            delta_steps[i] = 0;
            durations[i] = 0.0f;
            continue;
        }

        // Soft limit check
        if (targets_deg[i] < _params[i].min_limit_deg || targets_deg[i] > _params[i].max_limit_deg) {
            _fault = FAULT_LIMIT_EXCEEDED;
            _fault_joint = i + 1;
            _state = STATE_FAULT;
            return false;
        }

        int32_t targ = (int32_t)round(targets_deg[i] * _params[i].steps_per_deg);
        _target_steps[i] = targ;
        _start_steps[i]  = _current_steps[i];

        delta_steps[i] = abs(targ - _current_steps[i]);
        _step_dir[i] = (targ >= _current_steps[i]) ? 1 : -1;

        // Joint duration at individual max speed scaled by percentage
        float joint_max_steps_s = _params[i].max_speed_deg_s * _params[i].steps_per_deg * speed_factor;
        durations[i] = (float)delta_steps[i] / max(100.0f, joint_max_steps_s);

        if (durations[i] > max_duration) {
            max_duration = durations[i];
        }
    }

    // Master axis has maximum step delta
    int32_t max_steps = 0;
    for (uint8_t i = 0; i < 6; i++) {
        if (mask[i] && delta_steps[i] > max_steps) {
            max_steps = delta_steps[i];
        }
    }

    if (max_steps == 0) {
        // Already at target
        _active_seq = seq;
        _quiet_move = quiet;
        _achieved_flag = !quiet;
        _state = STATE_IDLE;
        return true;
    }

    // Set DIR pins
    const uint8_t dir_pins[6] = {PIN_J1_DIR, PIN_J2_DIR, PIN_J3_DIR, PIN_J4_DIR, PIN_J5_DIR, PIN_J6_DIR};
    for (uint8_t i = 0; i < 6; i++) {
        digitalWrite(dir_pins[i], (_step_dir[i] > 0) ? HIGH : LOW);
    }

    // Configure Timer 1 interrupt period to match master axis step rate
    // Step frequency = max_steps / max_duration (bounded between 200 Hz and 25 kHz)
    float master_freq = constrain((float)max_steps / max_duration, 200.0f, 25000.0f);
    uint16_t ocr_val = (uint16_t)constrain((2000000.0f / master_freq) - 1.0f, 79.0f, 10000.0f);

    cli();
    OCR1A = ocr_val;
    for (uint8_t i = 0; i < 6; i++) {
        _step_delta[i] = delta_steps[i];
        _dda_accumulator[i] = 0;
    }
    _master_steps = max_steps;
    _master_count = 0;
    _active_seq = seq;
    _quiet_move = quiet;
    _achieved_flag = false;
    _state = STATE_MOVING;
    _isr_running = true;
    sei();

    return true;
}

void MotionEngine::isr_step_tick() {
    if (!_isr_running || _state != STATE_MOVING) {
        return;
    }

    const uint8_t step_pins[6] = {PIN_J1_STEP, PIN_J2_STEP, PIN_J3_STEP, PIN_J4_STEP, PIN_J5_STEP, PIN_J6_STEP};

    // Coordinated multi-axis Bresenham / DDA step pulse generation
    for (uint8_t i = 0; i < 6; i++) {
        if (_step_delta[i] > 0) {
            _dda_accumulator[i] += _step_delta[i];
            if (_dda_accumulator[i] >= _master_steps) {
                _dda_accumulator[i] -= _master_steps;
                // High step pulse
                digitalWrite(step_pins[i], HIGH);
                _current_steps[i] += _step_dir[i];
                // Short pulse width (~2us)
                digitalWrite(step_pins[i], LOW);
            }
        }
    }

    _master_count++;
    if (_master_count >= _master_steps) {
        _isr_running = false;
        _state = STATE_SETTLING;
        _settling_start_ms = millis();
    }
}

void MotionEngine::update(const float current_encoder_angles[6]) {
    check_hardware_faults();

    if (_state == STATE_MOVING) {
        // Monitor following error for lost steps
        for (uint8_t i = 0; i < 6; i++) {
            float commanded_deg = (float)_current_steps[i] / _params[i].steps_per_deg;
            float err = abs(commanded_deg - current_encoder_angles[i]);
            if (err > _params[i].lost_steps_limit) {
                _isr_running = false;
                _fault = FAULT_LOST_STEPS;
                _fault_joint = i + 1;
                _state = STATE_FAULT;
                return;
            }
        }
    } else if (_state == STATE_SETTLING) {
        // Wait settling window (150ms) for vibrations to damp
        if (millis() - _settling_start_ms >= SETTLING_TIME_MS) {
            bool all_ok = true;
            for (uint8_t i = 0; i < 6; i++) {
                float target_deg = (float)_target_steps[i] / _params[i].steps_per_deg;
                float err = abs(target_deg - current_encoder_angles[i]);
                if (err > _params[i].settling_deadband) {
                    all_ok = false;
                    break;
                }
            }

            _state = STATE_IDLE;
            if (!_quiet_move) {
                _achieved_flag = true;
            }
        }
    }
}

void MotionEngine::check_hardware_faults() {
    const uint8_t fault_pins[6] = {PIN_J1_FAULT, PIN_J2_FAULT, PIN_J3_FAULT, PIN_J4_FAULT, PIN_J5_FAULT, PIN_J6_FAULT};
    for (uint8_t i = 0; i < 6; i++) {
        if (digitalRead(fault_pins[i]) == LOW) {
            _isr_running = false;
            _fault = FAULT_DRIVER_FAULT;
            _fault_joint = i + 1;
            _state = STATE_FAULT;
            digitalWrite(PIN_DRV_ENABLE, HIGH); // Disable drivers
            return;
        }
    }
}

void MotionEngine::emergency_stop() {
    _isr_running = false;
    _state = STATE_STOPPED;
    _fault = FAULT_EMERGENCY_STOP;
    digitalWrite(PIN_DRV_ENABLE, HIGH); // Disable drivers
}

void MotionEngine::clear_fault() {
    _fault = FAULT_NONE;
    _fault_joint = 0;
    _state = STATE_IDLE;
    digitalWrite(PIN_DRV_ENABLE, LOW); // Re-enable drivers
}

void MotionEngine::set_gripper(uint8_t pos_0_100) {
    uint8_t pwm_val = (uint8_t)map(pos_0_100, 0, 100, 0, 255);
    analogWrite(PIN_GRIPPER_PWM, pwm_val);
}

void MotionEngine::set_joint_params(uint8_t joint_idx, const JointMotionParams& params) {
    if (joint_idx < 6) {
        _params[joint_idx] = params;
    }
}

void MotionEngine::zero_steps(uint8_t joint_idx) {
    if (joint_idx < 6) {
        _current_steps[joint_idx] = 0;
        _target_steps[joint_idx] = 0;
        _start_steps[joint_idx] = 0;
    }
}

float MotionEngine::get_stepper_angle(uint8_t joint_idx) const {
    if (joint_idx < 6 && _params[joint_idx].steps_per_deg > 0.001f) {
        return (float)_current_steps[joint_idx] / _params[joint_idx].steps_per_deg;
    }
    return 0.0f;
}

int32_t MotionEngine::get_stepper_steps(uint8_t joint_idx) const {
    return (joint_idx < 6) ? _current_steps[joint_idx] : 0;
}
