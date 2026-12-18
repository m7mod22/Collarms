"""Unit tests for virtual Arduino simulator (scripts/arduino_simulator.py)."""

import os
import sys
import threading
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.arm_link import SerialArmLink
from app.core.protocol import (
    AckResponse,
    ArmState,
    DoneResponse,
    EnvironmentResponse,
    EventResponse,
    MoveJointsCommand,
    PingCommand,
    PongResponse,
    PositionResponse,
    StatusResponse,
    StopCommand,
)
from scripts.arduino_simulator import ArduinoSimulator


def test_arduino_simulator_serial_link():
    port_a = "/tmp/ttyACM_test_a"
    port_b = "/tmp/ttyACM_test_b"

    sim = ArduinoSimulator(port_a=port_a, port_b=port_b)
    try:
        # Start simulator background threads (I/O, motion, telemetry)
        for arm in sim.arms.values():
            threading.Thread(target=sim._arm_io_loop, args=(arm,), daemon=True).start()
            threading.Thread(target=sim._arm_motion_loop, args=(arm,), daemon=True).start()
            threading.Thread(target=sim._arm_pos_telemetry_loop, args=(arm,), daemon=True).start()
            threading.Thread(target=sim._arm_env_telemetry_loop, args=(arm,), daemon=True).start()

        time.sleep(0.1)

        # Connect SerialArmLink to the virtual port (Protocol 2.1 CRC-8 verified)
        link = SerialArmLink("arm_a", port=port_a, baudrate=250000, timeout_s=0.1, verify_firmware=True)
        responses = []
        link.add_listener(lambda r: responses.append(r))

        assert link.connect() is True
        assert link.is_connected is True

        # Periodic Heartbeat Thread (matches Collarms control loop)
        stop_heartbeat = False
        def hb_worker():
            seq = 1
            while not stop_heartbeat:
                link.send(PingCommand(seq=seq))
                seq += 1
                time.sleep(0.04)

        hb_thread = threading.Thread(target=hb_worker, daemon=True)
        hb_thread.start()

        # 1. Test PING -> PONG
        time.sleep(0.1)
        pongs = [r for r in responses if isinstance(r, PongResponse)]
        assert len(pongs) >= 1

        # 2. Test Telemetry streaming (POS at 50Hz, ENV at 10Hz with 24V J2 TB6600 profile)
        pos_packets = [r for r in responses if isinstance(r, PositionResponse)]
        assert len(pos_packets) > 0
        assert len(pos_packets[-1].stepper_angles_deg) == 6
        assert len(pos_packets[-1].encoder_angles_deg) == 6

        env_packets = [r for r in responses if isinstance(r, EnvironmentResponse)]
        assert len(env_packets) > 0
        assert len(env_packets[-1].temperatures_c) == 6
        assert len(env_packets[-1].currents_ma) == 6
        assert env_packets[-1].currents_ma[1] > 1000.0  # J2 NEMA 23 TB6600 holding current

        # 3. Test MoveJ: MOVE -> OK MOVE -> DONE
        move_cmd = MoveJointsCommand(
            seq=101,
            targets_dict={1: 15.0, 2: 20.0},
            speed_pct=100.0,
        )
        assert link.send(move_cmd) is True

        # Wait for ACK
        time.sleep(0.1)
        acks = [r for r in responses if isinstance(r, AckResponse) and r.seq == 101]
        assert len(acks) >= 1

        # Wait for motion to finish and settle
        time.sleep(0.9)
        done = [r for r in responses if isinstance(r, DoneResponse) and r.seq == 101]
        assert len(done) >= 1

        # Stepper angle should now be at target
        assert abs(sim.arms["arm_a"].stepper_angles[0] - 15.0) < 0.5
        assert abs(sim.arms["arm_a"].stepper_angles[1] - 20.0) < 0.5

        # 4. Test STOP
        assert link.send(StopCommand()) is True
        time.sleep(0.05)
        assert sim.arms["arm_a"].state == "IDLE"

        stop_heartbeat = True
        link.disconnect()
        assert link.is_connected is False

    finally:
        sim.cleanup()


def test_arduino_simulator_fault_injection():
    port_a = "/tmp/ttyACM_fault_a"
    port_b = "/tmp/ttyACM_fault_b"

    sim = ArduinoSimulator(port_a=port_a, port_b=port_b)
    try:
        for arm in sim.arms.values():
            threading.Thread(target=sim._arm_io_loop, args=(arm,), daemon=True).start()
            threading.Thread(target=sim._arm_motion_loop, args=(arm,), daemon=True).start()
            threading.Thread(target=sim._arm_pos_telemetry_loop, args=(arm,), daemon=True).start()
            threading.Thread(target=sim._arm_env_telemetry_loop, args=(arm,), daemon=True).start()

        time.sleep(0.1)

        link = SerialArmLink("arm_a", port=port_a, baudrate=250000, timeout_s=0.1, verify_firmware=True)
        responses = []
        link.add_listener(lambda r: responses.append(r))
        assert link.connect() is True

        stop_heartbeat = False
        def hb_worker():
            seq = 1
            while not stop_heartbeat:
                link.send(PingCommand(seq=seq))
                seq += 1
                time.sleep(0.04)
        hb_thread = threading.Thread(target=hb_worker, daemon=True)
        hb_thread.start()

        # Inject lost steps fault on Joint 2
        with sim.lock:
            sim.arms["arm_a"].injected_fault_joint = 2
            sim.arms["arm_a"].injected_fault_type = "lost_steps"

        # Send MOVE command
        link.send(MoveJointsCommand(seq=202, targets_dict={2: 30.0}, speed_deg_s=90.0, speed_pct=100.0))

        # Wait for motion and settling
        time.sleep(0.9)

        # Protocol 2.1 EVT FAULT + STATUS FAULT + LOSS should arrive
        from app.core.protocol import LostStepsResponse

        events = [r for r in responses if isinstance(r, EventResponse) and "fault" in r.name.lower()]
        statuses = [r for r in responses if isinstance(r, StatusResponse) and r.state == ArmState.FAULT]
        losses = [r for r in responses if isinstance(r, LostStepsResponse)]
        assert len(events) >= 1 or len(statuses) >= 1
        assert len(losses) >= 1
        assert any(r.lost_steps[1] >= 155 for r in losses)
        if events:
            assert "lost_steps" in " ".join(events[0].args).lower()

    finally:
        stop_heartbeat = True
        time.sleep(0.06)
        link.disconnect()
        sim.cleanup()


if __name__ == "__main__":
    test_arduino_simulator_serial_link()
    test_arduino_simulator_fault_injection()
    print("ALL SIMULATOR AND FAULT INJECTION TESTS PASSED!")
