#include "protocol_parser.h"
#include <string.h>
#include <stdlib.h>

ProtocolParser::ProtocolParser(MotionEngine& engine, SensorReader& sensors)
    : _engine(engine),
      _sensors(sensors),
      _rx_idx(0),
      _last_ping_ms(0) {
    _rx_buf[0] = '\0';
}

void ProtocolParser::begin() {
    Serial.begin(SERIAL_BAUD_RATE);
    _last_ping_ms = millis();
}

void ProtocolParser::poll() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (_rx_idx > 0) {
                _rx_buf[_rx_idx] = '\0';
                parse_line(_rx_buf);
                _rx_idx = 0;
            }
        } else if (_rx_idx < sizeof(_rx_buf) - 1) {
            _rx_buf[_rx_idx++] = c;
        }
    }
}

void ProtocolParser::parse_line(char* line) {
    // Trim leading whitespace
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    char* token = strtok(line, " ");
    if (!token) return;

    if (strcmp(token, "PING") == 0) {
        char* seq_str = strtok(nullptr, " ");
        uint32_t seq = seq_str ? strtoul(seq_str, nullptr, 10) : 0;
        _last_ping_ms = millis();
        Serial.print(F("PONG "));
        Serial.println(seq);

    } else if (strcmp(token, "MOVE") == 0) {
        handle_move(strtok(nullptr, ""), false);

    } else if (strcmp(token, "MOVE_Q") == 0) {
        handle_move(strtok(nullptr, ""), true);

    } else if (strcmp(token, "STOP") == 0) {
        _engine.emergency_stop();
        Serial.println(F("ACK 0"));

    } else if (strcmp(token, "HOME") == 0) {
        handle_home(strtok(nullptr, ""));

    } else if (strcmp(token, "JOG") == 0) {
        handle_jog(strtok(nullptr, ""));

    } else if (strcmp(token, "CONFIG") == 0) {
        handle_config(strtok(nullptr, ""));

    } else if (strcmp(token, "SET_ZERO") == 0) {
        handle_set_zero(strtok(nullptr, ""));

    } else if (strcmp(token, "CLEAR_FAULT") == 0) {
        char* seq_str = strtok(nullptr, " ");
        uint32_t seq = seq_str ? strtoul(seq_str, nullptr, 10) : 0;
        _engine.clear_fault();
        send_ack(seq);

    } else if (strcmp(token, "GRIPPER") == 0) {
        char* seq_str = strtok(nullptr, " ");
        char* pos_str = strtok(nullptr, " ");
        uint32_t seq = seq_str ? strtoul(seq_str, nullptr, 10) : 0;
        uint8_t pos = pos_str ? (uint8_t)atoi(pos_str) : 0;
        _engine.set_gripper(pos);
        send_ack(seq);

    } else {
        Serial.print(F("ERR INVALID_COMMAND: "));
        Serial.println(token);
    }
}

void ProtocolParser::handle_move(char* args, bool quiet) {
    if (!args) {
        Serial.println(F("ERR MOVE_SYNTAX"));
        return;
    }

    char* seq_str = strtok(args, " ");
    if (!seq_str) return;
    uint32_t seq = strtoul(seq_str, nullptr, 10);

    float targets[6] = {0.0f};
    bool  mask[6]    = {false};
    float speed_pct  = 100.0f;

    // Remaining tokens can be J1=val .. J6=val, V=pct, or positional floats
    char* param = strtok(nullptr, " ");
    uint8_t positional_idx = 0;

    while (param) {
        if ((param[0] == 'J' || param[0] == 'j') && param[1] >= '1' && param[1] <= '6' && param[2] == '=') {
            uint8_t j_idx = param[1] - '1';
            targets[j_idx] = atof(&param[3]);
            mask[j_idx] = true;
        } else if ((param[0] == 'V' || param[0] == 'v') && param[1] == '=') {
            speed_pct = atof(&param[2]);
        } else if (positional_idx < 6) {
            targets[positional_idx] = atof(param);
            mask[positional_idx] = true;
            positional_idx++;
        }
        param = strtok(nullptr, " ");
    }

    if (_engine.move_j(seq, targets, mask, speed_pct, quiet)) {
        send_ack(seq);
    } else {
        send_fault(seq, _engine.get_fault_joint(), "MOVE_REJECTED");
    }
}

void ProtocolParser::handle_config(char* args) {
    if (!args) return;
    char* seq_str = strtok(args, " ");
    uint32_t seq = seq_str ? strtoul(seq_str, nullptr, 10) : 0;

    // Format: CONFIG <seq> J<id> zero=<raw> counts_deg=<val> steps_deg=<val> min=<val> max=<val>
    char* j_str = strtok(nullptr, " ");
    if (!j_str || (j_str[0] != 'J' && j_str[0] != 'j')) {
        Serial.print(F("CONFIG_OK "));
        Serial.println(seq);
        return;
    }

    uint8_t joint_idx = j_str[1] - '1';
    if (joint_idx >= 6) return;

    JointCalibration cal;
    JointMotionParams mot;

    cal.zero_offset = 0;
    cal.counts_per_deg = DEFAULT_COUNTS_PER_DEG;
    cal.sign = 1;
    cal.temp_beta = 3950.0f;
    cal.current_scale = 26.4f;

    mot.steps_per_deg = DEFAULT_STEPS_PER_DEG;
    mot.max_speed_deg_s = 90.0f;
    mot.max_accel_deg_s2 = 180.0f;
    mot.settling_deadband = DEFAULT_DEADBAND_DEG;
    mot.lost_steps_limit = DEFAULT_LOST_STEPS_DEG;
    mot.min_limit_deg = -170.0f;
    mot.max_limit_deg = 170.0f;

    char* token = strtok(nullptr, " ");
    while (token) {
        if (strncmp(token, "zero=", 5) == 0) {
            cal.zero_offset = atol(&token[5]);
        } else if (strncmp(token, "counts_deg=", 11) == 0) {
            cal.counts_per_deg = atof(&token[11]);
        } else if (strncmp(token, "steps_deg=", 10) == 0) {
            mot.steps_per_deg = atof(&token[10]);
        } else if (strncmp(token, "min=", 4) == 0) {
            mot.min_limit_deg = atof(&token[4]);
        } else if (strncmp(token, "max=", 4) == 0) {
            mot.max_limit_deg = atof(&token[4]);
        } else if (strncmp(token, "sign=", 5) == 0) {
            cal.sign = atoi(&token[5]);
        }
        token = strtok(nullptr, " ");
    }

    _sensors.set_calibration(joint_idx, cal);
    _engine.set_joint_params(joint_idx, mot);

    Serial.print(F("CONFIG_OK "));
    Serial.println(seq);
}

void ProtocolParser::handle_set_zero(char* args) {
    if (!args) return;
    char* seq_str = strtok(args, " ");
    char* j_str   = strtok(nullptr, " ");
    uint32_t seq = seq_str ? strtoul(seq_str, nullptr, 10) : 0;
    uint8_t joint_id = j_str ? atoi(j_str) : 0;

    if (joint_id >= 1 && joint_id <= 6) {
        _sensors.zero_encoder(joint_id - 1);
        _engine.zero_steps(joint_id - 1);
    } else if (joint_id == 0) {
        for (uint8_t i = 0; i < 6; i++) {
            _sensors.zero_encoder(i);
            _engine.zero_steps(i);
        }
    }

    send_ack(seq);
}

void ProtocolParser::handle_home(char* args) {
    uint32_t seq = 0;
    uint8_t joint_id = 0;
    if (args) {
        char* tok1 = strtok(args, " ");
        char* tok2 = strtok(nullptr, " ");
        if (tok2) {
            seq = strtoul(tok1, nullptr, 10);
            joint_id = (uint8_t)atoi(tok2);
        } else if (tok1) {
            uint32_t val = strtoul(tok1, nullptr, 10);
            if (val <= 6) {
                joint_id = (uint8_t)val;
            } else {
                seq = val;
            }
        }
    }

    float zeros[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    bool mask[6] = {false, false, false, false, false, false};
    if (joint_id >= 1 && joint_id <= 6) {
        mask[joint_id - 1] = true;
    } else {
        for (uint8_t i = 0; i < 6; i++) mask[i] = true;
    }

    if (_engine.move_j(seq, zeros, mask, 25.0f, false)) {
        send_ack(seq);
    } else {
        send_fault(seq, _engine.get_fault_joint(), "HOME_REJECTED");
    }
}

void ProtocolParser::handle_jog(char* args) {
    if (!args) {
        Serial.println(F("ERR JOG_SYNTAX"));
        return;
    }
    char* tok1 = strtok(args, " ");
    char* tok2 = strtok(nullptr, " ");
    char* tok3 = strtok(nullptr, " ");

    uint32_t seq = 0;
    uint8_t joint_id = 1;
    float velocity = 0.0f;

    if (tok3) {
        seq = strtoul(tok1, nullptr, 10);
        joint_id = (uint8_t)atoi(tok2);
        velocity = atof(tok3);
    } else if (tok2) {
        joint_id = (uint8_t)atoi(tok1);
        velocity = atof(tok2);
    }

    if (joint_id >= 1 && joint_id <= 6) {
        uint8_t idx = joint_id - 1;
        float current_ang = _engine.get_stepper_angle(idx);
        float delta = velocity * 0.1f;
        float target = current_ang + delta;
        float targets[6] = {0};
        bool mask[6] = {false};
        targets[idx] = target;
        mask[idx] = true;
        _engine.move_j(seq, targets, mask, abs(velocity) > 0 ? abs(velocity) : 25.0f, true);
        send_ack(seq);
    } else {
        Serial.println(F("ERR INVALID_JOINT"));
    }
}

void ProtocolParser::send_ack(uint32_t seq) {
    Serial.print(F("ACK "));
    Serial.println(seq);
}

void ProtocolParser::send_achieved(uint32_t seq) {
    Serial.print(F("ACHIEVED "));
    Serial.println(seq);
}

void ProtocolParser::send_fault(uint32_t seq, uint8_t joint, const char* reason) {
    Serial.print(F("FAULT "));
    Serial.print(seq);
    Serial.print(F(" J"));
    Serial.print(joint);
    Serial.print(F(" "));
    Serial.println(reason);
}

void ProtocolParser::send_pos(uint32_t seq) {
    Serial.print(F("POS "));
    Serial.print(seq);

    // Stepper angles
    for (uint8_t i = 0; i < 6; i++) {
        Serial.print(' ');
        Serial.print(_engine.get_stepper_angle(i), 2);
    }

    // Encoder angles
    for (uint8_t i = 0; i < 6; i++) {
        Serial.print(' ');
        Serial.print(_sensors.get_joint_data(i).measured_angle, 2);
    }
    Serial.println();
}

void ProtocolParser::send_env(uint32_t seq) {
    Serial.print(F("ENV "));
    Serial.print(seq);

    // Temperatures
    for (uint8_t i = 0; i < 6; i++) {
        Serial.print(' ');
        Serial.print(_sensors.get_joint_data(i).temperature_c, 1);
    }

    // Currents
    for (uint8_t i = 0; i < 6; i++) {
        Serial.print(' ');
        Serial.print(_sensors.get_joint_data(i).current_ma, 0);
    }
    Serial.println();
}

void ProtocolParser::send_ctrl(uint32_t seq) {
    const DeltaControllerData& ctrl = _sensors.get_delta_controller_data();
    Serial.print(F("CTRL "));
    Serial.print(seq);

    for (uint8_t i = 0; i < 6; i++) {
        Serial.print(' ');
        Serial.print(ctrl.adc_raw[i]);
    }
    Serial.print(' ');
    Serial.print(ctrl.clutch_pressed ? 1 : 0);
    Serial.print(' ');
    Serial.print(ctrl.gripper_pressed ? 1 : 0);
    Serial.print(' ');
    Serial.print(ctrl.op_pressed ? 1 : 0);
    Serial.println();
}

bool ProtocolParser::is_heartbeat_alive() const {
    return (millis() - _last_ping_ms <= WATCHDOG_TIMEOUT_MS);
}
