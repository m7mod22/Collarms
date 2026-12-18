"""Comprehensive Integration Tests for Dual-Arm System with ROS2 & Replicated Arduino.

Tests:
1. URDF Parsing and Kinematic Parameter Alignment
2. Collision Clearance Evaluation & CommandGate Tripping (SAFE -> SLOW -> STOP)
3. Replicated Arduino Communication & Telemetry Streaming
4. Dual-Arm Two-Lane Program Execution over Simulated Hardware
"""

from __future__ import annotations

import math
import os
import time
from pathlib import Path

import pytest

from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate, SafetyState
from app.core.kinematics import ArmKinematicParams, ArmKinematics, CartesianPose, JointPose
from app.core.program import (
    CommandActionType,
    MotionPathType,
    ProgramCommand,
    ProgramRunner,
    ProgramState,
    ProgramValidator,
    TwoLaneProgram,
    WaitCondition,
)
from app.core.protocol import (
    AckResponse,
    ArmState,
    GetPosCommand,
    GetStatusCommand,
    GripperCommand,
    HomeCommand,
    MoveJointsCommand,
    PingCommand,
    PongResponse,
    PositionResponse,
    StatusResponse,
    StopCommand,
)
from app.core.ros_client import CollisionCalculator, RosClientBridge


class TestUrdfAndKinematicsConsistency:
    """Verifies that URDF file and Python kinematics engine are 100% in agreement."""

    def test_urdf_file_exists_and_matches_specs(self):
        urdf_path = Path("ros2_ws/src/arm_description/urdf/robot.urdf")
        assert urdf_path.exists(), f"URDF file not found at {urdf_path}"

        content = urdf_path.read_text()
        assert "arm_a_base_mount" in content
        assert "arm_b_base_mount" in content
        assert "-0.499736" in content  # Arm A at -500 mm J1 axis
        assert "0.499736" in content   # Arm B at +500 mm J1 axis
        assert "LINK2.STL" in content
        assert "LINK7.STL" in content
        assert 'length="0.200"' in content  # 200 mm gripper placeholder rod

    def test_kinematics_link_lengths_and_mounting(self):
        kin_a = ArmKinematics(ArmKinematicParams(arm_name="arm_a"))
        kin_b = ArmKinematics(ArmKinematicParams(arm_name="arm_b"))

        assert kin_a.params.base_x == -500.0
        assert kin_b.params.base_x == 500.0
        assert kin_a.params.joint_signs == (1, -1, -1, 1, -1, 1)
        assert kin_b.params.joint_signs == (-1, -1, -1, 1, -1, 1)

        # Horizontal reach of CAD arm + 200 mm gripper rod (~830.2 mm)
        assert math.isclose(kin_a.params.reach_mm, 830.19, abs_tol=0.5)

        # Forward kinematics at [0, 0, 0, 0, 0, 0] (horizontal zero posture)
        pose_local = kin_a.forward_kinematics([0.0] * 6, frame="local")
        assert math.isclose(pose_local.x, 830.19, abs_tol=1.5)
        assert math.isclose(pose_local.z, 225.64, abs_tol=1.5)

        # In workcell frame:
        pose_cell_a = kin_a.forward_kinematics([0.0] * 6, frame="cell")
        assert math.isclose(pose_cell_a.x, 330.19, abs_tol=1.5)

        pose_cell_b = kin_b.forward_kinematics([0.0] * 6, frame="cell")
        assert math.isclose(pose_cell_b.x, -330.19, abs_tol=1.5)

        # Inverted J2 (-40 deg) on both arms matches height
        p_a = kin_a.forward_kinematics([0.0, -40.0, 0.0, 0.0, 0.0, 0.0], frame="cell")
        p_b = kin_b.forward_kinematics([0.0, -40.0, 0.0, 0.0, 0.0, 0.0], frame="cell")
        assert math.isclose(p_a.z, p_b.z, abs_tol=0.5)

        # SRDF disables link_3 <-> link_5 and link_3 <-> link_6 so J4 wrist rotation never false-triggers
        srdf_text = Path("ros2_ws/src/arm_moveit_config/config/robot.srdf").read_text()
        assert 'link1="arm_a_link_3" link2="arm_a_link_5"' in srdf_text
        assert 'link1="arm_b_link_3" link2="arm_b_link_5"' in srdf_text


class TestCollisionClearanceAndGateTrip:
    """Verifies dual-arm spatial collision evaluation and automatic gate intervention."""

    def test_upright_position_clearance(self):
        calc = CollisionCalculator()
        dist = calc.compute_minimum_distance_mm([0.0, -170.0, 140.0, 0.0, 0.0, 0.0], [0.0, -170.0, 140.0, 0.0, 0.0, 0.0])
        assert dist > 300.0
        assert calc.evaluate_safety_state(dist) == SafetyState.SAFE

    def test_j4_rotation_never_triggers_false_collision(self):
        calc = CollisionCalculator()
        for j4 in (-180.0, -90.0, -45.0, 0.0, 45.0, 90.0, 180.0):
            dist = calc.compute_minimum_distance_mm([0.0, -170.0, 140.0, j4, 0.0, 0.0], [0.0, -170.0, 140.0, j4, 0.0, 0.0])
            assert calc.evaluate_safety_state(dist) == SafetyState.SAFE
            assert dist > 300.0

    def test_reaching_collision_trips_gate(self):
        link_a = FakeArmLink(arm_name="arm_a", initial_angles=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0])
        link_b = FakeArmLink(arm_name="arm_b", initial_angles=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0])
        link_a.connect()
        link_b.connect()
        gate = CommandGate({"arm_a": link_a, "arm_b": link_b})

        bridge = RosClientBridge(gate=gate, enable_ros=False)
        bridge.start()

        try:
            # Both arms stretch horizontally across center (0 deg)
            bridge.update_joint_positions("arm_a", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            bridge.update_joint_positions("arm_b", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

            state, dist = bridge.step_evaluation()
            assert dist < 50.0
            assert state == SafetyState.STOP
            assert gate.safety_state == SafetyState.STOP

            # Verify that motion commands are blocked when gate is in STOP state
            sent, reason = gate.submit_command("arm_a", MoveJointsCommand([0.0] * 6, speed_deg_s=20.0))
            assert sent is False, f"CommandGate must block motion when SafetyState is STOP (got {reason})"
        finally:
            bridge.stop()
            link_a.disconnect()
            link_b.disconnect()


class TestReplicatedArduinoLink:
    """Verifies that software-replicated Arduino links obey the protocol completely."""

    def test_ping_pong_heartbeat(self):
        link = FakeArmLink(arm_name="arm_a")
        link.connect()

        received_pong = []
        link.add_listener(lambda resp: received_pong.append(resp) if isinstance(resp, PongResponse) else None)

        assert link.send(PingCommand(seq=42))
        assert len(received_pong) == 1
        assert received_pong[0].seq == 42
        link.disconnect()

    def test_simulated_motion_execution(self):
        link = FakeArmLink(arm_name="arm_a")
        link.connect()

        # Command move to [10, 20, 30, 0, 0, 0] at 100 deg/s
        link.send(MoveJointsCommand([10.0, 20.0, 30.0, 0.0, 0.0, 0.0], speed_deg_s=100.0))
        assert link.state in (ArmState.MOVING, ArmState.IDLE)

        # Wait briefly for simulation physics loop to step (Arm A starts at [0,-170,140] moving toward [10,20,30])
        time.sleep(0.3)
        assert link.current_angles[0] > 0.0
        assert link.current_angles[1] > -170.0
        assert link.current_angles[2] < 140.0

        # Command Stop
        link.send(StopCommand())
        assert link.state == ArmState.STOPPED
        stopped_pos = list(link.current_angles)

        time.sleep(0.1)
        # Position must hold
        assert math.isclose(link.current_angles[0], stopped_pos[0], abs_tol=1e-2)

        link.disconnect()


class TestDualArmProgramExecutionOnReplicatedHardware:
    """Executes a coordinated two-lane dual-arm program on simulated hardware without errors."""

    def test_synchronized_dual_arm_execution(self):
        link_a = FakeArmLink(arm_name="arm_a")
        link_b = FakeArmLink(arm_name="arm_b")
        link_a.connect()
        link_b.connect()
        gate = CommandGate({"arm_a": link_a, "arm_b": link_b})

        program = TwoLaneProgram(name="ReplicatedHWTest")

        # Arm A lane
        c_a1 = ProgramCommand(
            action_type=CommandActionType.POINT,
            name="A_Approach",
            joint_angles_deg=[0.0, 15.0, 0.0, 0.0, 0.0, 0.0],
            path_type=MotionPathType.POINT_TO_POINT,
            speed_deg_s=60.0,
        )
        c_a2 = ProgramCommand(
            action_type=CommandActionType.GRIPPER_OPEN,
            name="A_GripOpen",
            gripper_angle=80,
        )
        program.add_command("arm_a", c_a1)
        program.add_command("arm_a", c_a2)

        # Arm B lane
        c_b1 = ProgramCommand(
            action_type=CommandActionType.POINT,
            name="B_Approach",
            joint_angles_deg=[0.0, -15.0, 0.0, 0.0, 0.0, 0.0],
            path_type=MotionPathType.POINT_TO_POINT,
            speed_deg_s=60.0,
        )
        c_b2 = ProgramCommand(
            action_type=CommandActionType.GRIPPER_CLOSE,
            name="B_GripClose",
            gripper_angle=40,
        )
        program.add_command("arm_b", c_b1)
        program.add_command("arm_b", c_b2)

        # Validate no cycle/deadlock
        result = ProgramValidator.validate(program)
        assert result.valid is True
        assert result.errors == []

        # Execute on gate
        runner = ProgramRunner(gate=gate)
        runner.load_program(program)
        runner.start()

        # Run until completed or max timeout 5.0s (starting from [0,-170,140] -> +15 takes ~3.1s at 60 deg/s)
        t_start = time.time()
        while runner.state == ProgramState.RUNNING and (time.time() - t_start) < 5.0:
            time.sleep(0.05)

        assert runner.state == ProgramState.COMPLETED
        assert link_a.gripper_position == 100
        assert link_b.gripper_position == 40

        link_a.disconnect()
        link_b.disconnect()


def test_ros_safety_state_collision_overrides_analytical():
    """Verifies MoveIt2 /safety_state COLLISION is latched and not overwritten by analytical SAFE."""
    from types import SimpleNamespace

    link_a = FakeArmLink(arm_name="arm_a")
    link_b = FakeArmLink(arm_name="arm_b")
    gate = CommandGate({"arm_a": link_a, "arm_b": link_b})
    bridge = RosClientBridge(gate=gate, enable_ros=False)

    # Arms are far apart analytically (0 deg -> 1200 mm), yet MoveIt2 reports COLLISION
    bridge._on_ros_safety_state(SimpleNamespace(data="COLLISION"))
    assert gate.safety_state == SafetyState.STOP

    state, dist = bridge.step_evaluation()
    assert state == SafetyState.STOP
    assert gate.safety_state == SafetyState.STOP

    # Once MoveIt2 reports SAFE, analytical SAFE takes over
    bridge._on_ros_safety_state(SimpleNamespace(data="SAFE"))
    state, dist = bridge.step_evaluation()
    assert state == SafetyState.SAFE
    assert gate.safety_state == SafetyState.SAFE


def test_main_window_collision_signal_updates_badge():
    """Verifies MainWindow feeds joint telemetry to RosClientBridge and updates collision_badge."""
    import os
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    from PySide6.QtWidgets import QApplication
    from app.core.protocol import PositionResponse
    from app.ui.main_window import MainWindow

    app = QApplication.instance() or QApplication([])
    link_a = FakeArmLink(arm_name="arm_a", initial_angles=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0])
    link_b = FakeArmLink(arm_name="arm_b", initial_angles=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0])
    gate = CommandGate({"arm_a": link_a, "arm_b": link_b})

    win = MainWindow(gate=gate, arm_links={"arm_a": link_a, "arm_b": link_b}, auto_start_ros2=False)
    try:
        win.ros_bridge.step_evaluation()
        app.processEvents()
        assert win.collision_badge.text() == "Far"

        # Feed horizontal colliding joint angles through MainWindow telemetry slot
        win._on_telemetry_received(
            "arm_a",
            PositionResponse(stepper_angles_deg=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                             encoder_angles_deg=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )
        win._on_telemetry_received(
            "arm_b",
            PositionResponse(stepper_angles_deg=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                             encoder_angles_deg=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )
        win.ros_bridge.step_evaluation()
        app.processEvents()

        assert gate.safety_state == SafetyState.STOP
        assert gate.is_estop_active is True
        assert win.estop_btn.isChecked() is True
        assert win.estop_btn.text() == "E-STOP ENGAGED (CLICK TO CLEAR)"
        assert win.collision_badge.text() == "Collided!"
        assert "#742a2a" in win.collision_badge.styleSheet()

        # Click E-STOP ENGAGED (CLICK TO CLEAR) -> must defreeze even before arms separate
        link_a.connect()
        link_b.connect()
        win.estop_btn.click()
        app.processEvents()
        assert gate.is_estop_active is False
        assert win.estop_btn.isChecked() is False
        assert win.estop_btn.text() == "EMERGENCY STOP"

        # 50 Hz evaluation while still in collision zone must NOT re-freeze E-Stop
        win.ros_bridge.step_evaluation()
        app.processEvents()
        assert gate.is_estop_active is False
        ok, _ = gate.submit_command("arm_a", MoveJointsCommand([0.0] * 6, speed_deg_s=20.0))
        assert ok is True

        # Move back to safe folded home pose
        win._on_telemetry_received(
            "arm_a",
            PositionResponse(stepper_angles_deg=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0],
                             encoder_angles_deg=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0]),
        )
        win._on_telemetry_received(
            "arm_b",
            PositionResponse(stepper_angles_deg=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0],
                             encoder_angles_deg=[0.0, -170.0, 140.0, 0.0, 0.0, 0.0]),
        )
        win.ros_bridge.step_evaluation()
        import time
        time.sleep(0.03)
        app.processEvents()

        assert gate.safety_state == SafetyState.SAFE
        assert win.collision_badge.text() == "Far"
    finally:
        link_a.disconnect()
        link_b.disconnect()
        win.close()

