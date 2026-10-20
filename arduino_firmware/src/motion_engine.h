#pragma once

#include <Arduino.h>
#include "config.h"

enum MotionState {
    STATE_IDLE = 0,
    STATE_MOVING,
    STATE_SETTLING,
    STATE_STOPPED,
    STATE_FAULT
};

enum MotionFault {
    FAULT_NONE = 0,
    FAULT_HEARTBEAT_TIMEOUT = 1,
    FAULT_LIMIT_EXCEEDED = 2,
    FAULT_LOST_STEPS = 3,
    FAULT_EMERGENCY_STOP = 4,
    FAULT_INVALID_COMMAND = 5,
    FAULT_COMMUNICATION_ERROR = 6,
    FAULT_DRIVER_FAULT = 7,
    FAULT_OVERTEMP = 8,
    FAULT_OVERCURRENT = 9
};

struct JointMotionParams {
    float steps_per_deg;       // Motor steps per output joint degree
    float max_speed_deg_s;     // Maximum velocity
    float max_accel_deg_s2;    // Maximum acceleration
    float settling_deadband;   // Deadband in degrees (e.g. 0.5)
    float lost_steps_limit;    // Following error threshold (e.g. 3.0)
    float min_limit_deg;       // Software negative limit
    float max_limit_deg;       // Software positive limit
};

class MotionEngine {
public:
    MotionEngine();
    void begin();

    // Command API
    bool move_j(uint32_t seq, const float targets_deg[6], const bool mask[6], float speed_pct, bool quiet);
    void emergency_stop();
    void clear_fault();
    void set_gripper(uint8_t pos_0_100);

    // Periodic state machine update (called in loop())
    void update(const float current_encoder_angles[6]);

    // Configuration
    void set_joint_params(uint8_t joint_idx, const JointMotionParams& params);
    void zero_steps(uint8_t joint_idx);

    // Status queries
    MotionState get_state() const { return _state; }
    MotionFault get_fault() const { return _fault; }
    uint8_t     get_fault_joint() const { return _fault_joint; }
    uint32_t    get_active_seq() const { return _active_seq; }
    bool        has_achieved() const { return _achieved_flag; }
    void        clear_achieved_flag() { _achieved_flag = false; }

    float       get_stepper_angle(uint8_t joint_idx) const;
    int32_t     get_stepper_steps(uint8_t joint_idx) const;

    // ISR step execution hook
    void isr_step_tick();

private:
    MotionState _state;
    MotionFault _fault;
    uint8_t     _fault_joint;

    uint32_t _active_seq;
    bool     _quiet_move;
    bool     _achieved_flag;
    uint32_t _settling_start_ms;

    JointMotionParams _params[6];

    // Stepper positions in integer steps
    volatile int32_t _current_steps[6];
    int32_t          _target_steps[6];
    int32_t          _start_steps[6];

    // Multi-axis DDA interpolator in ISR
    volatile int32_t _step_delta[6];
    volatile int8_t  _step_dir[6];
    volatile int32_t _dda_accumulator[6];
    volatile int32_t _master_steps;
    volatile int32_t _master_count;
    volatile bool    _isr_running;

    void setup_timer1();
    void stop_timer1();
    void check_hardware_faults();
};
