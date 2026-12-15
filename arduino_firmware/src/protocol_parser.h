#pragma once

#include <Arduino.h>
#include "motion_engine.h"
#include "sensor_reader.h"

class ProtocolParser {
public:
    ProtocolParser(MotionEngine& engine, SensorReader& sensors);
    void begin();

    // Poll serial input non-blockingly
    void poll();

    // Telemetry senders
    void send_pos(uint32_t seq);
    void send_env(uint32_t seq);
    void send_ctrl(uint32_t seq);
    void send_achieved(uint32_t seq);
    void send_fault(uint32_t seq, uint8_t joint, const char* reason);
    void send_ack(uint32_t seq);

    // Watchdog check: returns true if heartbeat is alive
    bool is_heartbeat_alive() const;

private:
    MotionEngine& _engine;
    SensorReader& _sensors;

    char     _rx_buf[128];
    uint8_t  _rx_idx;
    uint32_t _last_ping_ms;

    void parse_line(char* line);
    void handle_move(char* args, bool quiet);
    void handle_home(char* args);
    void handle_jog(char* args);
    void handle_config(char* args);
    void handle_set_zero(char* args);
};
