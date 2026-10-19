"""Unit tests for ROS2 bridge, collision distance computation, and safety state updates."""

import pytest

from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate, SafetyState
from app.core.kinematics import ArmKinematicParams, ArmKinematics
from app.core.ros_client import CollisionCalculator, RosClientBridge


@pytest.fixture
def gate_setup():
    link_a = FakeArmLink(arm_name="arm_a")
    link_b = FakeArmLink(arm_name="arm_b")
    link_a.connect()
    link_b.connect()
    gate = CommandGate({"arm_a": link_a, "arm_b": link_b})
    return gate, link_a, link_b


class TestCollisionDistanceCalculator:
    def test_zero_position_clearance(self):
        # In zero position, Arm A is at X=-250 and Arm B is at X=+250
        calc = CollisionCalculator()
        joints_a = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        joints_b = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        distance_mm = calc.compute_minimum_distance_mm(joints_a, joints_b)
        # Should be comfortably safe (> 200 mm)
        assert distance_mm > 200.0

    def test_reaching_towards_each_other(self):
        # Both arms pitch forward towards table center (X=0)
        calc = CollisionCalculator()
        # Arm A reaches +X (pitch forward)
        joints_a = [0.0, 60.0, -30.0, 0.0, 0.0, 0.0]
        # Arm B reaches -X in local (which is +X cell frame, facing Arm A)
        joints_b = [0.0, 60.0, -30.0, 0.0, 0.0, 0.0]

        distance_mm = calc.compute_minimum_distance_mm(joints_a, joints_b)
        state = calc.evaluate_safety_state(distance_mm)
        assert isinstance(state, SafetyState)
        assert distance_mm < 200.0


class TestRosClientBridge:
    def test_bridge_headless_mode(self, gate_setup):
        gate, link_a, link_b = gate_setup
        bridge = RosClientBridge(gate=gate, enable_ros=False)
        bridge.start()

        # Update joint states
        bridge.update_joint_positions("arm_a", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        bridge.update_joint_positions("arm_b", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Step evaluation
        bridge.step_evaluation()

        assert gate.safety_state == SafetyState.SAFE
        assert gate.min_distance_mm > 200.0

        bridge.stop()
