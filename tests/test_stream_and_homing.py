"""Unit tests for Quad-Terminal Stream Routing, Terminal Command Parsing, and Sequential Homing."""

import time
import pytest

from app.core.arm_link import FakeArmLink
from app.core.gate import (
    CommandGate,
    SafetyState,
    StreamChannel,
    TerminalStreamRouter,
    parse_terminal_command,
)
from app.core.protocol import (
    JogCommand,
    MoveJointsCommand,
    GripperCommand,
    StopCommand,
    HomeCommand,
)


@pytest.fixture
def gate_setup():
    link_a = FakeArmLink(arm_name="arm_a")
    link_b = FakeArmLink(arm_name="arm_b")
    link_a.connect()
    link_b.connect()
    gate = CommandGate({"arm_a": link_a, "arm_b": link_b})
    return gate, link_a, link_b


class TestStreamRouter:
    def test_routing_to_subscribers(self):
        router = TerminalStreamRouter()
        received_enc = []
        received_all = []

        router.subscribe(StreamChannel.ENCODER, lambda tag, text: received_enc.append((tag, text)))
        router.subscribe(None, lambda tag, text: received_all.append((tag, text)))  # All channels

        router.route(StreamChannel.ENCODER, "[ENC]", "arm_a: J1=45.0, J2=0.0")
        router.route(StreamChannel.PROTOCOL, "[PROTO]", "TX: PING")

        assert len(received_enc) == 1
        assert received_enc[0][1] == "arm_a: J1=45.0, J2=0.0"
        assert len(received_all) == 2

    def test_buffer_history(self):
        router = TerminalStreamRouter(max_history=5)
        for i in range(10):
            router.route(StreamChannel.SYSTEM_SAFETY, "[SAFETY]", f"msg {i}")

        history = router.get_history(StreamChannel.SYSTEM_SAFETY)
        assert len(history) == 5
        assert history[-1].text == "msg 9"


class TestTerminalCommandParser:
    def test_parse_jog(self, gate_setup):
        gate, link_a, _ = gate_setup
        arm, cmd = parse_terminal_command("JOG arm_a 1 25.0")
        assert arm == "arm_a"
        assert isinstance(cmd, JogCommand)
        assert cmd.joint_id == 1
        assert cmd.velocity_deg_s == 25.0

    def test_parse_move(self, gate_setup):
        arm, cmd = parse_terminal_command("MOVE arm_b 10.0 20.0 30.0 0.0 -10.0 5.0 45.0")
        assert arm == "arm_b"
        assert isinstance(cmd, MoveJointsCommand)
        assert cmd.joint_angles_deg == [10.0, 20.0, 30.0, 0.0, -10.0, 5.0]
        assert cmd.speed_deg_s == 45.0

    def test_parse_gripper(self, gate_setup):
        arm, cmd = parse_terminal_command("GRIPPER arm_a 100")
        assert arm == "arm_a"
        assert isinstance(cmd, GripperCommand)
        assert cmd.position == 100

    def test_parse_home(self, gate_setup):
        arm, cmd = parse_terminal_command("HOME arm_a 2")
        assert arm == "arm_a"
        assert isinstance(cmd, HomeCommand)
        assert cmd.joint_id == 2

    def test_parse_stop_and_estop(self, gate_setup):
        gate, _, _ = gate_setup
        ok, msg = gate.execute_terminal_string("ESTOP")
        assert ok is True
        assert gate.is_estop_active is True

        ok, msg = gate.execute_terminal_string("RESET")
        assert ok is True
        assert gate.is_estop_active is False


class TestSequentialHoming:
    def test_homing_single_arm(self, gate_setup):
        gate, link_a, _ = gate_setup
        ok, msg = gate.home_arm("arm_a")
        assert ok is True

    def test_homing_rejected_under_estop(self, gate_setup):
        gate, _, _ = gate_setup
        gate.trigger_estop()
        ok, msg = gate.home_arm("arm_a")
        assert ok is False
        assert "Emergency Stop" in msg

    def test_homing_rejected_under_collision_stop(self, gate_setup):
        gate, _, _ = gate_setup
        gate.set_safety_state(SafetyState.STOP, min_distance_mm=15.0)
        ok, msg = gate.home_all()
        assert ok is False
        assert "collision" in msg.lower() or "stop" in msg.lower()

    def test_sequential_homing_all(self, gate_setup):
        gate, link_a, link_b = gate_setup
        ok, msg = gate.home_all()
        assert ok is True
