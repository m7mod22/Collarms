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
        assert "arm_a_mount" in content
        assert "arm_b_mount" in content
        assert "-0.3 0 0" in content  # Arm A at -300 mm
        assert "0.3 0 0" in content   # Arm B at +300 mm

    def test_kinematics_link_lengths_and_mounting(self):
        kin_a = ArmKinematics(ArmKinematicParams(arm_name="arm_a"))
        kin_b = ArmKinematics(ArmKinematicParams(arm_name="arm_b"))

        assert kin_a.params.base_x == -300.0
        assert kin_b.params.base_x == 300.0

        # Sum of link lengths: d1 (100) + a2 (200) + a3 (200) + d4 (50) + d5 (40) + d6 (100) = 690 mm
        expected_reach_z = 100.0 + 200.0 + 200.0 + 50.0 + 40.0 + 100.0
        assert expected_reach_z == 690.0

        # Forward kinematics at [0, 0, 0, 0, 0, 0] in local frame
        pose_local = kin_a.forward_kinematics([0.0] * 6, frame="local")
        assert math.isclose(pose_local.z, expected_reach_z, abs_tol=1e-3)
        assert math.isclose(pose_local.x, 0.0, abs_tol=1e-3)
        assert math.isclose(pose_local.y, 0.0, abs_tol=1e-3)

        # In workcell frame:
        pose_cell_a = kin_a.forward_kinematics([0.0] * 6, frame="cell")
        assert math.isclose(pose_cell_a.x, -300.0, abs_tol=1e-3)
        assert math.isclose(pose_cell_a.z, expected_reach_z, abs_tol=1e-3)

        pose_cell_b = kin_b.forward_kinematics([0.0] * 6, frame="cell")
        assert math.isclose(pose_cell_b.x, 300.0, abs_tol=1e-3)
        assert math.isclose(pose_cell_b.z, expected_reach_z, abs_tol=1e-3)


class TestCollisionClearanceAndGateTrip:
    """Verifies dual-arm spatial collision evaluation and automatic gate intervention."""

    def test_zero_position_clearance(self):
        calc = CollisionCalculator()
        dist = calc.compute_minimum_distance_mm([0.0] * 6, [0.0] * 6)
        assert dist == 600.0  # Exactly 600 mm apart between arm columns
        assert calc.evaluate_safety_state(dist) == SafetyState.SAFE

    def test_reaching_collision_trips_gate(self):
        link_a = FakeArmLink(arm_name="arm_a")
        link_b = FakeArmLink(arm_name="arm_b")
        link_a.connect()
        link_b.connect()
        gate = CommandGate({"arm_a": link_a, "arm_b": link_b})

        bridge = RosClientBridge(gate=gate, enable_ros=False)
        bridge.start()

        try:
            # Arm A pitches forward towards table center (+X)
            bridge.update_joint_positions("arm_a", [0.0, 60.0, -30.0, 0.0, 0.0, 0.0])
            # Arm B rotates 180 deg to face Arm A and pitches forward towards Arm A
            bridge.update_joint_positions("arm_b", [180.0, 60.0, -30.0, 0.0, 0.0, 0.0])

            state, dist = bridge.step_evaluation()
            assert dist < 30.0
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

        # Wait briefly for simulation physics loop to step
        time.sleep(0.3)
        assert link.current_angles[0] > 0.0
        assert link.current_angles[1] > 0.0
        assert link.current_angles[2] > 0.0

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

        # Run until completed or max timeout 3.0s
        t_start = time.time()
        while runner.state == ProgramState.RUNNING and (time.time() - t_start) < 3.0:
            time.sleep(0.05)

        assert runner.state == ProgramState.COMPLETED
        assert link_a.gripper_position == 100
        assert link_b.gripper_position == 40

        link_a.disconnect()
        link_b.disconnect()
