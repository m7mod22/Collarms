"""Unit tests for app.core.arm_link and app.core.gate modules."""

import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate, SafetyState
from app.core.protocol import (
    ArmState,
    ClearFaultCommand,
    JogCommand,
    MoveJointsCommand,
    PingCommand,
    PongResponse,
    PositionResponse,
    StopCommand,
)


def test_fake_arm_link_lifecycle():
    link = FakeArmLink("arm_a", initial_angles=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    responses = []

    link.add_listener(lambda resp: responses.append(resp))
    assert link.connect() is True
    assert link.is_connected is True

    # Ping test
    link.send(PingCommand(seq=1))
    time.sleep(0.05)
    pongs = [r for r in responses if isinstance(r, PongResponse)]
    assert len(pongs) >= 1
    assert pongs[0].seq == 1

    # Move test
    link.send(MoveJointsCommand(joint_angles_deg=[10.0, 20.0, 30.0, 40.0, 50.0, 60.0], speed_deg_s=200.0))
    time.sleep(0.2)
    pos_reports = [r for r in responses if isinstance(r, PositionResponse)]
    assert len(pos_reports) > 0
    # Current angles should have advanced towards target
    assert link.current_angles[0] > 0.0

    # Stop test
    link.send(StopCommand())
    assert link.state == ArmState.STOPPED

    link.disconnect()
    assert link.is_connected is False


def test_command_gate_safety_and_estop():
    link_a = FakeArmLink("arm_a")
    link_b = FakeArmLink("arm_b")
    link_a.connect()
    link_b.connect()

    gate = CommandGate(
        arm_links={"arm_a": link_a, "arm_b": link_b},
        slow_speed_scale=0.5,
    )

    # 1. Normal SAFE state
    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([10, 10, 10, 10, 10, 10], speed_deg_s=40))
    assert ok is True

    # 2. SLOW safety state - scales speed
    gate.set_safety_state(SafetyState.SLOW, min_distance_mm=45.0)
    assert gate.safety_state == SafetyState.SLOW
    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([20, 20, 20, 20, 20, 20], speed_deg_s=40))
    assert ok is True
    # In fake arm, target speed should be scaled to 20 (40 * 0.5)
    assert link_a.speed_deg_s == 20.0

    # 3. STOP safety state - blocks motion
    gate.set_safety_state(SafetyState.STOP, min_distance_mm=15.0)
    assert gate.safety_state == SafetyState.STOP
    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([30, 30, 30, 30, 30, 30]))
    assert ok is False
    assert "rejected" in msg.lower() or "blocked" in msg.lower()

    # 4. E-STOP activation
    gate.set_safety_state(SafetyState.SAFE, min_distance_mm=100.0)
    gate.trigger_estop("Test E-stop")
    assert gate.is_estop_active is True
    assert link_a.state == ArmState.STOPPED
    assert link_b.state == ArmState.STOPPED

    # Motion must be rejected under E-Stop
    ok, msg = gate.submit_command("arm_a", JogCommand(joint_id=1, velocity_deg_s=10))
    assert ok is False
    assert "emergency stop" in msg.lower()

    # Release E-Stop
    gate.clear_estop()
    assert gate.is_estop_active is False
    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([0, 0, 0, 0, 0, 0]))
    assert ok is True

    link_a.disconnect()
    link_b.disconnect()


if __name__ == "__main__":
    test_fake_arm_link_lifecycle()
    test_command_gate_safety_and_estop()
    print("ALL GATE AND LINK TESTS PASSED SUCCESSFULLY!")
