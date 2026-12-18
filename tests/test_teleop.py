"""Unit tests for DualDeltaTeleopController (app.core.teleop)."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path
from typing import Dict, List

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.kinematics import ArmKinematicParams, ArmKinematics, DeltaKinematicParams, DeltaKinematics
from app.core.protocol import (
    ArmState,
    CommandType,
    DeltaControllerResponse,
    GripperCommand,
    MoveJointsCommand,
)
from app.core.teleop import DualDeltaTeleopController


class DummyArmLink(BaseArmLink):
    """Minimal deterministic BaseArmLink mock for testing CommandGate & Teleop."""

    def __init__(self, arm_name: str, initial_angles: List[float] | None = None) -> None:
        super().__init__(arm_name)
        self._connected = True
        self.state = ArmState.IDLE
        self.current_angles = list(initial_angles or [0.0, -25.0, 50.0, 0.0, 0.0, 0.0])
        self.target_angles = list(self.current_angles)
        self.sent_commands: List[CommandType] = []

    def connect(self) -> bool:
        self._connected = True
        return True

    def disconnect(self) -> None:
        self._connected = False

    def send(self, command: CommandType) -> bool:
        self.sent_commands.append(command)
        if isinstance(command, MoveJointsCommand):
            self.target_angles = list(command.joint_angles_deg)
            self.current_angles = list(command.joint_angles_deg)
        return True


def _make_adc_for_delta_pose(
    delta_kin: DeltaKinematics,
    xyz_mm: List[float],
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
    scale_adc: int = 512,
    adc_zero: float = 512.0,
    deg_per_adc: float = 0.26393,
) -> List[int]:
    th_deg = delta_kin.inverse_kinematics(xyz_mm)
    assert th_deg is not None
    chans = [
        int(round(adc_zero + th_deg[0] / deg_per_adc)),
        int(round(adc_zero + th_deg[1] / deg_per_adc)),
        int(round(adc_zero + th_deg[2] / deg_per_adc)),
        int(round(adc_zero + pitch_deg / deg_per_adc)),
        int(round(adc_zero + roll_deg / deg_per_adc)),
        int(scale_adc),
    ]
    return [max(0, min(1023, c)) for c in chans]


def _make_system():
    links: Dict[str, DummyArmLink] = {
        "arm_a": DummyArmLink("arm_a"),
        "arm_b": DummyArmLink("arm_b"),
    }
    gate = CommandGate(arm_links=links)
    teleop = DualDeltaTeleopController(gate=gate, arm_links=links)
    return links, gate, teleop


def test_no_qt_imports():
    cmd = [
        sys.executable,
        "-c",
        "import sys, app.core.teleop; qt = [m for m in sys.modules if 'Qt' in m or 'PySide' in m]; assert not qt, qt",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr


def test_operation_timer_and_physical_op_button():
    _, _, teleop = _make_system()
    dk = DeltaKinematics(DeltaKinematicParams())
    home_adcs = _make_adc_for_delta_pose(dk, [0.0, 0.0, -340.0])

    # Idle initially
    assert teleop.session_active is False
    assert teleop.get_elapsed_seconds(now_s=10.0) == 0.0

    # Physical pen Start/End button rising edge starts shared session
    teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=home_adcs, op_pressed=True),
        now_s=100.0,
    )
    assert teleop.session_active is True
    assert teleop.get_elapsed_seconds(now_s=112.5) == pytest.approx(12.5)

    # Holding op_pressed stays active (edge-triggered, no flicker)
    teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=home_adcs, op_pressed=True),
        now_s=101.0,
    )
    assert teleop.session_active is True

    # Release and press on pen B ends shared operation & freezes timer
    teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=home_adcs, op_pressed=False),
        now_s=102.0,
    )
    teleop.on_controller_telemetry(
        "arm_b",
        DeltaControllerResponse(raw_adc=home_adcs, op_pressed=True),
        now_s=115.0,
    )
    assert teleop.session_active is False
    assert teleop.get_elapsed_seconds(now_s=200.0) == pytest.approx(15.0)
    assert len(teleop.operation_history) == 1
    assert teleop.operation_history[0].operation_number == 1
    assert teleop.operation_history[0].duration_seconds == pytest.approx(15.0)
    assert teleop.get_total_operations_duration_s() == pytest.approx(15.0)


def test_gripper_toggle_uses_custom_close_target():
    links, _, teleop = _make_system()
    dk = DeltaKinematics(DeltaKinematicParams())
    home_adcs = _make_adc_for_delta_pose(dk, [0.0, 0.0, -340.0])

    teleop.set_gripper_close_target("arm_a", 28)
    teleop.start_operation(now_s=1.0)

    # Rising edge 1 -> closes to custom 28%
    teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=home_adcs, gripper_pressed=True),
        now_s=1.1,
    )
    # Release
    teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=home_adcs, gripper_pressed=False),
        now_s=1.2,
    )
    # Rising edge 2 -> opens back to 100%
    teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=home_adcs, gripper_pressed=True),
        now_s=1.3,
    )

    grip_cmds = [c for c in links["arm_a"].sent_commands if isinstance(c, GripperCommand)]
    assert [c.position for c in grip_cmds] == [28, 100]


def test_delta_translation_and_roll_pitch_drive_arm_with_clutch_reanchor():
    links, _, teleop = _make_system()
    dk = DeltaKinematics(DeltaKinematicParams())
    kin_a = ArmKinematics(ArmKinematicParams("arm_a"))
    initial_q = list(links["arm_a"].current_angles)
    initial_xyz = kin_a.forward_kinematics(initial_q, frame="local")

    teleop.set_speed_modifier(100.0)
    teleop.start_operation(now_s=0.0)

    # 1. Anchor at pen home [0, 0, -340]
    adcs_home = _make_adc_for_delta_pose(dk, [0.0, 0.0, -340.0], pitch_deg=0.0, roll_deg=0.0, scale_adc=512)
    teleop.on_controller_telemetry("arm_a", DeltaControllerResponse(raw_adc=adcs_home), now_s=0.02)

    # 2. Move pen +15 mm X, +10 mm Z and rotate pitch=+18 deg, roll=-25 deg over ~1.3s (65 ticks at 50 Hz)
    adcs_moved = _make_adc_for_delta_pose(dk, [15.0, 0.0, -330.0], pitch_deg=18.0, roll_deg=-25.0, scale_adc=512)
    t = 0.04
    for _ in range(65):
        diag = teleop.on_controller_telemetry("arm_a", DeltaControllerResponse(raw_adc=adcs_moved), now_s=t)
        t += 0.02

    move_cmds = [c for c in links["arm_a"].sent_commands if isinstance(c, MoveJointsCommand)]
    assert len(move_cmds) > 0
    final_q = links["arm_a"].current_angles
    assert final_q[4] == pytest.approx(18.0, abs=1.5)
    assert final_q[5] == pytest.approx(-25.0, abs=1.5)

    final_xyz = kin_a.forward_kinematics(final_q, frame="local")
    # Pen displacement (15, 0, +10) scaled by mid pot K should move tool positively along X & Z
    assert final_xyz.x > initial_xyz.x + 5.0
    assert final_xyz.z > initial_xyz.z + 5.0
    assert diag.scale_k == pytest.approx((0.25 + 2.50) / 2.0, abs=0.05)

    # 3. Engage Clutch and move pen away while held -> NO MoveJointsCommand dispatched
    sent_before_clutch = len(links["arm_a"].sent_commands)
    adcs_clutch_move = _make_adc_for_delta_pose(dk, [-20.0, 15.0, -350.0], pitch_deg=-10.0, roll_deg=15.0)
    diag_paused = teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=adcs_clutch_move, clutch_pressed=True),
        now_s=t,
    )
    assert diag_paused.clutch_active is True
    assert "CLUTCH PAUSED" in diag_paused.gate_status
    assert len(links["arm_a"].sent_commands) == sent_before_clutch

    # 4. Release Clutch at the new pen pose -> re-anchors with ZERO jump
    diag_rel = teleop.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(raw_adc=adcs_clutch_move, clutch_pressed=False),
        now_s=t + 0.02,
    )
    assert diag_rel.clutch_active is False
    assert len(links["arm_a"].sent_commands) == sent_before_clutch


def test_estop_blocks_teleop_commands_through_gate():
    links, gate, teleop = _make_system()
    dk = DeltaKinematics(DeltaKinematicParams())
    teleop.start_operation(now_s=0.0)

    adcs_home = _make_adc_for_delta_pose(dk, [0.0, 0.0, -340.0])
    teleop.on_controller_telemetry("arm_a", DeltaControllerResponse(raw_adc=adcs_home), now_s=0.02)

    gate.trigger_estop()
    adcs_move = _make_adc_for_delta_pose(dk, [20.0, 0.0, -325.0], pitch_deg=10.0, roll_deg=10.0)
    diag = teleop.on_controller_telemetry("arm_a", DeltaControllerResponse(raw_adc=adcs_move), now_s=0.05)

    assert "Blocked" in diag.gate_status
    assert len([c for c in links["arm_a"].sent_commands if isinstance(c, MoveJointsCommand)]) == 0
