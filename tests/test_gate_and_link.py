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


def test_command_gate_viability_checks():
    from app.core.protocol import HomeCommand

    link_a = FakeArmLink("arm_a")
    link_b = FakeArmLink("arm_b")
    link_a.connect()
    link_b.connect()

    gate = CommandGate({"arm_a": link_a, "arm_b": link_b})

    # 1. Drive hardware joint bounds allowed (+/-200 on J1) & out-of-bounds rejected
    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([200.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert ok is True, msg
    with link_a._lock:
        link_a.current_angles = [0.0] * 6
        link_a.target_angles = [0.0] * 6
        link_a.state = ArmState.IDLE
    gate._arm_moving["arm_a"] = False

    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([250.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert ok is False
    assert "not viable" in msg.lower()

    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([0.0, 45.0, 0.0, 0.0, 0.0, 0.0]))
    assert ok is False
    assert "not viable" in msg.lower()
    ok, msg = gate.submit_command("arm_b", MoveJointsCommand([0.0, 45.0, 0.0, 0.0, 0.0, 0.0]))
    assert ok is False
    assert "not viable" in msg.lower()

    # 2. HomeCommand pre-checked by Predictive Guard (folded home [0, -170, 140, 0, 0, 0])
    gate.set_collision_predictor(
        lambda arm, q: (SafetyState.STOP, 10.0) if list(q[:3]) == [0.0, -170.0, 140.0] else (SafetyState.SAFE, 300.0)
    )
    ok, msg = gate.submit_command("arm_a", HomeCommand())
    assert ok is False
    assert "predictive guard" in msg.lower()

    # 3. Symmetric follower collision blocks leader move before leader executes
    gate.enable_collaboration_mode("arm_b", "symmetric", "arm_a")
    gate.set_collision_predictor(
        lambda arm, q: (SafetyState.STOP, 15.0) if arm == "arm_b" else (SafetyState.SAFE, 300.0)
    )
    ok, msg = gate.submit_command("arm_a", MoveJointsCommand([15.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    assert ok is False
    assert "symmetric follower" in msg.lower()
    assert link_a.target_angles == [0.0] * 6

    link_a.disconnect()
    link_b.disconnect()


def test_fake_arm_link_parallel_coordinated_motion():
    """Verify all 6 joints move proportionally in parallel and arrive simultaneously."""
    link = FakeArmLink("arm_a", initial_angles=[0.0] * 6)
    link.connect()
    try:
        targets = [10.0, 25.0, 50.0, 5.0, 15.0, 30.0]
        link.send(MoveJointsCommand(joint_angles_deg=targets, speed_deg_s=50.0))
        # Mid-move (total duration ~1.0s): sample progress around 0.35s
        time.sleep(0.35)
        with link._lock:
            snap = list(link.current_angles)

        # Every joint should be actively moving in parallel at the same proportional fraction
        ratios = [snap[i] / targets[i] for i in range(6)]
        assert all(0.05 < r < 0.95 for r in ratios), f"Expected all joints mid-move simultaneously, got ratios={ratios}"
        for r in ratios[1:]:
            assert abs(r - ratios[0]) < 1e-4

        # Wait for move completion and verify all reach target together
        time.sleep(0.85)
        for i in range(6):
            assert abs(link.current_angles[i] - targets[i]) < 1e-3

        # Verify CommandGate speed scaling preserves speed_pct & quiet/seq metadata
        gate = CommandGate({"arm_a": link}, slow_speed_scale=0.5)
        gate.set_safety_state(SafetyState.SLOW, min_distance_mm=120.0)
        ok, _ = gate.submit_command(
            "arm_a",
            MoveJointsCommand(joint_angles_deg=[0.0] * 6, speed_deg_s=40.0, speed_pct=50.0, quiet=True),
        )
        assert ok is True
        assert link.speed_deg_s == 22.5  # speed_pct scaled 50% * 0.5 = 25% -> 25/100 * 90 = 22.5
    finally:
        link.disconnect()


def test_gate_blocks_inflight_midmove_bypass():
    """Verify CommandGate cannot be bypassed by queuing a second move before the first move finishes."""
    link_a = FakeArmLink("arm_a", initial_angles=[0.0] * 6)
    link_b = FakeArmLink("arm_b", initial_angles=[0.0] * 6)
    link_a.connect()
    link_b.connect()
    try:
        gate = CommandGate({"arm_a": link_a, "arm_b": link_b})

        # Pair predictor:
        # - J1=30, J2=0 (arm_b=0) -> SAFE
        # - J1=0,  J2=-45 (arm_b=0) -> SAFE
        # - J1=30, J2=-45 -> STOP (collision when both joints reach target!)
        # - arm_a J1=30 & arm_b J1=35 -> STOP (cross-arm collision at in-flight targets)
        # - arm_a J1 passing through 25..35 while moving -20 -> 80 -> STOP (swept path collision)
        def pair_pred(qa, qb):
            if abs(qa[0] - 30.0) < 5.0 and abs(qa[1] - (-45.0)) < 5.0:
                return SafetyState.STOP, 20.0
            if abs(qa[0] - 30.0) < 5.0 and abs(qb[0] - 35.0) < 5.0:
                return SafetyState.STOP, 25.0
            if 22.0 <= qa[0] <= 34.0 and qa[1] < -5.0:
                return SafetyState.STOP, 18.0
            return SafetyState.SAFE, 250.0

        gate.set_pair_collision_predictor(pair_pred)

        # 1. Same arm: move J1 -> 30 (SAFE), then before J1 arrives, move J2 -> -45 via targets_dict
        ok1, msg1 = gate.submit_command(
            "arm_a",
            MoveJointsCommand(joint_angles_deg=[30.0, 0.0, 0.0, 0.0, 0.0, 0.0], targets_dict={1: 30.0}, speed_deg_s=15.0),
        )
        assert ok1 is True, msg1
        # Mid-flight: link_a.current_angles[0] is still near 0, NOT 30
        ok2, msg2 = gate.submit_command(
            "arm_a",
            MoveJointsCommand(joint_angles_deg=[0.0, -45.0, 0.0, 0.0, 0.0, 0.0], targets_dict={2: -45.0}, speed_deg_s=15.0),
        )
        assert ok2 is False
        assert "predictive guard" in msg2.lower()

        # 2. Cross-arm: while arm_a is in flight to J1=30 (currently ~0), arm_b tries to move to J1=35
        ok3, msg3 = gate.submit_command(
            "arm_b",
            MoveJointsCommand(joint_angles_deg=[35.0, 0.0, 0.0, 0.0, 0.0, 0.0], targets_dict={1: 35.0}, speed_deg_s=15.0),
        )
        assert ok3 is False
        assert "predictive guard" in msg3.lower()

        # 3. Swept path: arm_a stops at J2=-10, J1=-20; moving J1 straight to +80 passes through 22..34 STOP
        link_a.send(StopCommand())
        with link_a._lock:
            link_a.current_angles = [-20.0, -10.0, 0.0, 0.0, 0.0, 0.0]
            link_a.target_angles = [-20.0, -10.0, 0.0, 0.0, 0.0, 0.0]
            link_a.state = ArmState.IDLE
        gate._arm_moving["arm_a"] = False
        ok4, msg4 = gate.submit_command(
            "arm_a",
            MoveJointsCommand(joint_angles_deg=[80.0, -10.0, 0.0, 0.0, 0.0, 0.0], speed_deg_s=30.0),
        )
        assert ok4 is False
        assert "predictive guard" in msg4.lower()
    finally:
        link_a.disconnect()
        link_b.disconnect()


if __name__ == "__main__":
    test_fake_arm_link_lifecycle()
    test_command_gate_safety_and_estop()
    test_command_gate_viability_checks()
    test_fake_arm_link_parallel_coordinated_motion()
    test_gate_blocks_inflight_midmove_bypass()
    print("ALL GATE AND LINK TESTS PASSED SUCCESSFULLY!")
