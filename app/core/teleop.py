"""Dual Delta-Pen Teleoperation Engine (Pure Python, Zero Qt Imports).

Maps two passive handheld 3-DOF Delta + 2-DOF wrist controllers (one per arm,
streamed over each Mega's serial CTRL packets) to 6-DOF robot arm motion:
- Delta platform translation (X, Y, Z) -> Arm end-effector (X, Y, Z) around calibrated home
- Pen wrist Pitch -> Arm J5
- Pen wrist Roll -> Arm J6
- J1..J4 solved via hybrid Damped Least Squares position IK
- Linear pen potentiometer -> Workspace scale factor K
- Pen Clutch button -> Hold-to-pause with bump-free re-anchoring on release
- Pen Gripper button -> Toggles between Open (100%) and UI Close Target (%)
- Pen Start/End button & UI buttons -> Shared Operation Session & duration timer

Architectural Rule: All motion and gripper commands route strictly through CommandGate.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import datetime
import math
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.kinematics import (
    ArmKinematicParams,
    ArmKinematics,
    DeltaKinematicParams,
    DeltaKinematics,
)
from app.core.protocol import (
    DeltaControllerResponse,
    GripperCommand,
    MoveJointsCommand,
)
from app.core.storage import TeleopOperationRecord


@dataclass
class EncoderChannelCalibration:
    """Linear conversion from 10-bit ADC (0..1023) to joint angle in degrees."""

    adc_zero: float = 512.0
    deg_per_adc: float = 0.26393  # ~270 deg / 1023 counts
    sign: int = 1

    def raw_to_deg(self, adc_val: float) -> float:
        return (float(adc_val) - self.adc_zero) * self.deg_per_adc * (1 if self.sign >= 0 else -1)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "adc_zero": float(self.adc_zero),
            "deg_per_adc": float(self.deg_per_adc),
            "sign": int(self.sign),
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> EncoderChannelCalibration:
        return cls(
            adc_zero=float(data.get("adc_zero", 512.0)),
            deg_per_adc=float(data.get("deg_per_adc", 0.26393)),
            sign=1 if int(data.get("sign", 1)) >= 0 else -1,
        )


@dataclass
class ArmTeleopConfig:
    """Per-arm configuration for Delta-Pen teleoperation."""

    arm_name: str
    enabled: bool = True
    delta_params: DeltaKinematicParams = field(default_factory=DeltaKinematicParams)
    # Encoders ordered: [th1, th2, th3, pitch, roll]
    encoders: List[EncoderChannelCalibration] = field(
        default_factory=lambda: [EncoderChannelCalibration() for _ in range(5)]
    )
    scale_adc_min: float = 0.0
    scale_adc_max: float = 1023.0
    scale_min: float = 0.25
    scale_max: float = 2.50
    scale_invert: bool = False
    r_map: List[List[float]] = field(
        default_factory=lambda: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    )
    gripper_close_target_pct: int = 15
    max_condition_number: float = 50.0
    v_lim_deg_s: Tuple[float, ...] = (28.0, 28.0, 36.0, 48.0, 48.0, 60.0)
    a_lim_deg_s2: Tuple[float, ...] = (48.0, 48.0, 48.0, 96.0, 96.0, 96.0)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "enabled": bool(self.enabled),
            "gripper_close_target_pct": int(self.gripper_close_target_pct),
            "scale_min": float(self.scale_min),
            "scale_max": float(self.scale_max),
            "scale_invert": bool(self.scale_invert),
            "r_map": [list(map(float, row)) for row in self.r_map],
            "encoders": [enc.to_dict() for enc in self.encoders],
        }

    @classmethod
    def from_dict(
        cls,
        arm_name: str,
        data: Dict[str, Any],
        delta_params: DeltaKinematicParams,
        max_condition_number: float = 50.0,
    ) -> ArmTeleopConfig:
        enc_list = data.get("encoders", [])
        encoders = [EncoderChannelCalibration.from_dict(e) for e in enc_list[:5]]
        while len(encoders) < 5:
            encoders.append(EncoderChannelCalibration())
        r_map = data.get("r_map", [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        return cls(
            arm_name=arm_name,
            enabled=bool(data.get("enabled", True)),
            delta_params=delta_params,
            encoders=encoders,
            scale_min=float(data.get("scale_min", 0.25)),
            scale_max=float(data.get("scale_max", 2.50)),
            scale_invert=bool(data.get("scale_invert", False)),
            r_map=[[float(v) for v in row[:3]] for row in r_map[:3]],
            gripper_close_target_pct=max(0, min(100, int(data.get("gripper_close_target_pct", 15)))),
            max_condition_number=float(max_condition_number),
        )


@dataclass
class TeleopArmDiagnostics:
    """Snapshot of live teleoperation state and diagnostics for UI rendering."""

    arm_name: str
    enabled: bool = True
    arm_connected: bool = False
    session_active: bool = False
    clutch_active: bool = False
    gripper_closed: bool = False
    gripper_target_pct: int = 100
    gripper_close_target_pct: int = 15
    op_btn_pressed: bool = False
    gripper_btn_pressed: bool = False
    raw_adc: Tuple[int, ...] = (512, 512, 512, 512, 512, 512)
    delta_angles_deg: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    target_j5_deg: float = 0.0
    target_j6_deg: float = 0.0
    scale_k: float = 1.0
    delta_xyz_mm: Optional[Tuple[float, float, float]] = None
    target_xyz_mm: Optional[Tuple[float, float, float]] = None
    arm_xyz_mm: Optional[Tuple[float, float, float]] = None
    tracking_error_mm: float = 0.0
    condition_number: float = float("inf")
    gate_status: str = "Idle"
    packets_received: int = 0


@dataclass
class _ArmRuntimeState:
    """Internal per-arm teleoperation filter, anchor, and edge-detection state."""

    anchored: bool = False
    home_d_mm: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, -200.0], dtype=float))
    home_a_mm: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    pitch_anchor_deg: float = 0.0
    roll_anchor_deg: float = 0.0
    j5_anchor_deg: float = 0.0
    j6_anchor_deg: float = 0.0
    qt_prev: Optional[np.ndarray] = None
    q_cmd: Optional[np.ndarray] = None
    vel_deg_s: np.ndarray = field(default_factory=lambda: np.zeros(6, dtype=float))
    vt_filtered: np.ndarray = field(default_factory=lambda: np.zeros(6, dtype=float))
    last_sent_q: Optional[np.ndarray] = None
    last_ctrl_time_s: Optional[float] = None
    last_tx_time_s: float = 0.0
    prev_clutch: bool = False
    prev_gripper_btn: bool = False
    prev_op_btn: bool = False
    gripper_closed: bool = False
    latest_raw_adc: Tuple[int, ...] = (512, 512, 512, 512, 512, 512)
    latest_p_pen: Optional[np.ndarray] = None
    latest_pitch_deg: float = 0.0
    latest_roll_deg: float = 0.0
    has_ctrl_packet: bool = False


class DualDeltaTeleopController:
    """Coordinates dual-arm Delta-Pen teleoperation through CommandGate."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        arm_kinematics: Optional[Dict[str, ArmKinematics]] = None,
        teleop_config: Optional[Dict[str, Any]] = None,
    ) -> None:
        self.gate = gate
        self.arm_links = arm_links
        self.arm_kinematics: Dict[str, ArmKinematics] = arm_kinematics or {
            name: ArmKinematics(ArmKinematicParams(arm_name=name))
            for name in ("arm_a", "arm_b")
        }

        self.configs: Dict[str, ArmTeleopConfig] = {}
        self.delta_kin: Dict[str, DeltaKinematics] = {}
        self._runtime: Dict[str, _ArmRuntimeState] = {}
        self._diagnostics: Dict[str, TeleopArmDiagnostics] = {}

        self.session_active: bool = False
        self.session_started_at: Optional[float] = None
        self._session_started_wall: Optional[str] = None
        self.elapsed_seconds: float = 0.0
        self.speed_modifier_pct: float = 60.0
        self.operation_history: List[TeleopOperationRecord] = []

        self.load_from_config(teleop_config or {})

    # ------------------------------------------------------------------
    # Configuration & Calibration
    # ------------------------------------------------------------------

    def load_from_config(self, cfg: Dict[str, Any]) -> None:
        """Apply teleop dictionary settings safely for both arms."""
        self.speed_modifier_pct = max(
            10.0, min(100.0, float(cfg.get("speed_modifier_pct", 60.0)))
        )
        max_cond = float(cfg.get("max_condition_number", 50.0))
        dp_raw = cfg.get("delta_params", {})
        dp = DeltaKinematicParams(
            Rb=float(dp_raw.get("Rb", 60.0)),
            Rp=float(dp_raw.get("Rp", 30.0)),
            rf=float(dp_raw.get("rf", 150.0)),
            re=float(dp_raw.get("re", 250.0)),
            phi_deg=tuple(float(x) for x in dp_raw.get("phi_deg", (-90.0, 30.0, 150.0))[:3]),
            theta_limits_deg=tuple(float(x) for x in dp_raw.get("theta_limits_deg", (-30.0, 75.0))[:2]),
            home_d=tuple(float(x) for x in dp_raw.get("home_d", (0.0, 0.0, -200.0))[:3]),
        )

        for arm_name in ("arm_a", "arm_b"):
            arm_cfg_dict = cfg.get(arm_name, {}) if isinstance(cfg.get(arm_name), dict) else {}
            arm_cfg = ArmTeleopConfig.from_dict(arm_name, arm_cfg_dict, dp, max_cond)
            self.configs[arm_name] = arm_cfg
            self.delta_kin[arm_name] = DeltaKinematics(dp)
            if arm_name not in self._runtime:
                self._runtime[arm_name] = _ArmRuntimeState()
            if arm_name not in self._diagnostics:
                self._diagnostics[arm_name] = TeleopArmDiagnostics(
                    arm_name=arm_name,
                    enabled=arm_cfg.enabled,
                    gripper_close_target_pct=arm_cfg.gripper_close_target_pct,
                )
            else:
                self._diagnostics[arm_name].enabled = arm_cfg.enabled
                self._diagnostics[arm_name].gripper_close_target_pct = arm_cfg.gripper_close_target_pct

    def export_config(self) -> Dict[str, Any]:
        """Serialize current calibration and teleop parameters for arms.yaml."""
        dp = self.configs["arm_a"].delta_params
        return {
            "speed_modifier_pct": float(self.speed_modifier_pct),
            "max_condition_number": float(self.configs["arm_a"].max_condition_number),
            "delta_params": {
                "Rb": dp.Rb,
                "Rp": dp.Rp,
                "rf": dp.rf,
                "re": dp.re,
                "phi_deg": list(dp.phi_deg),
                "theta_limits_deg": list(dp.theta_limits_deg),
                "home_d": list(dp.home_d),
            },
            "arm_a": self.configs["arm_a"].to_dict(),
            "arm_b": self.configs["arm_b"].to_dict(),
        }

    # ------------------------------------------------------------------
    # Shared Operation Session & Controls
    # ------------------------------------------------------------------

    def start_operation(self, now_s: Optional[float] = None) -> None:
        """Activate dual-arm teleoperation session and start/reset the operation timer."""
        now = time.monotonic() if now_s is None else float(now_s)
        if self.session_active:
            return
        self.session_active = True
        self.session_started_at = now
        self._session_started_wall = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.elapsed_seconds = 0.0
        for arm_name in ("arm_a", "arm_b"):
            rt = self._runtime[arm_name]
            rt.anchored = False
            rt.vel_deg_s[:] = 0.0
            rt.vt_filtered[:] = 0.0
            rt.last_ctrl_time_s = now
            if rt.has_ctrl_packet:
                self._anchor_arm(arm_name)
            diag = self._diagnostics[arm_name]
            diag.session_active = True
            diag.gate_status = "Session active — waiting/tracking" if diag.enabled else "Disabled"

    def end_operation(self, now_s: Optional[float] = None) -> None:
        """End teleoperation session, freeze duration, and log operation record."""
        now = time.monotonic() if now_s is None else float(now_s)
        was_active = self.session_active
        if self.session_active and self.session_started_at is not None:
            self.elapsed_seconds = max(0.0, now - self.session_started_at)
        self.session_active = False
        self.session_started_at = None

        if was_active:
            ended_wall = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            started_wall = self._session_started_wall or ended_wall
            next_num = (
                max((rec.operation_number for rec in self.operation_history), default=0) + 1
            )
            self.operation_history.append(
                TeleopOperationRecord(
                    operation_number=next_num,
                    started_at=started_wall,
                    ended_at=ended_wall,
                    duration_seconds=self.elapsed_seconds,
                )
            )
        self._session_started_wall = None

        for arm_name in ("arm_a", "arm_b"):
            rt = self._runtime[arm_name]
            rt.vel_deg_s[:] = 0.0
            rt.vt_filtered[:] = 0.0
            diag = self._diagnostics[arm_name]
            diag.session_active = False
            diag.gate_status = "Operation ended"

    def clear_operation_history(self) -> None:
        self.operation_history.clear()

    def get_total_operations_duration_s(self) -> float:
        return sum(rec.duration_seconds for rec in self.operation_history)

    def get_elapsed_seconds(self, now_s: Optional[float] = None) -> float:
        """Return active or last completed operation duration in seconds."""
        if self.session_active and self.session_started_at is not None:
            now = time.monotonic() if now_s is None else float(now_s)
            return max(0.0, now - self.session_started_at)
        return self.elapsed_seconds

    def set_speed_modifier(self, pct: float) -> None:
        self.speed_modifier_pct = max(10.0, min(100.0, float(pct)))

    def set_arm_enabled(self, arm_name: str, enabled: bool) -> None:
        if arm_name in self.configs:
            self.configs[arm_name].enabled = bool(enabled)
            self._diagnostics[arm_name].enabled = bool(enabled)
            if not enabled:
                self._runtime[arm_name].vel_deg_s[:] = 0.0
                self._diagnostics[arm_name].gate_status = "Disabled"

    def set_gripper_close_target(self, arm_name: str, pct: int) -> None:
        if arm_name in self.configs:
            clamped = max(0, min(100, int(pct)))
            self.configs[arm_name].gripper_close_target_pct = clamped
            self._diagnostics[arm_name].gripper_close_target_pct = clamped

    def toggle_gripper(self, arm_name: str) -> Tuple[bool, str]:
        """Toggle an arm gripper between Open (100%) and configured Close Target %."""
        cfg = self.configs.get(arm_name)
        rt = self._runtime.get(arm_name)
        diag = self._diagnostics.get(arm_name)
        if cfg is None or rt is None or diag is None:
            return False, f"Unknown arm: {arm_name}"

        next_closed = not rt.gripper_closed
        target_pos = cfg.gripper_close_target_pct if next_closed else 100
        accepted, reason = self.gate.submit_command(arm_name, GripperCommand(position=target_pos))
        if accepted:
            rt.gripper_closed = next_closed
            diag.gripper_closed = next_closed
            diag.gripper_target_pct = target_pos
            diag.gate_status = f"Gripper -> {target_pos}%"
        else:
            diag.gate_status = f"Gripper blocked: {reason}"
        return accepted, reason

    def set_home(self, arm_name: Optional[str] = None) -> bool:
        """Anchor Delta pen and Arm tool home pose(s) to current state without jumping."""
        targets = [arm_name] if arm_name in self._runtime else ["arm_a", "arm_b"]
        ok = True
        for name in targets:
            if not self._anchor_arm(name):
                ok = False
        return ok

    def capture_encoder_zeros(self, arm_name: str) -> bool:
        """Set ADC zero offsets of all 5 encoders to the latest received ADC values."""
        rt = self._runtime.get(arm_name)
        cfg = self.configs.get(arm_name)
        if rt is None or cfg is None or not rt.has_ctrl_packet:
            return False
        for i in range(5):
            cfg.encoders[i].adc_zero = float(rt.latest_raw_adc[i])
        return self._anchor_arm(arm_name)

    def get_diagnostics(self, arm_name: str) -> TeleopArmDiagnostics:
        diag = self._diagnostics[arm_name]
        link = self.arm_links.get(arm_name)
        diag.arm_connected = bool(link and link.is_connected)
        diag.session_active = self.session_active
        return diag

    # ------------------------------------------------------------------
    # Real-Time Telemetry Processing
    # ------------------------------------------------------------------

    def on_controller_telemetry(
        self,
        arm_name: str,
        resp: DeltaControllerResponse,
        now_s: Optional[float] = None,
    ) -> TeleopArmDiagnostics:
        """Process one CTRL packet from an arm's Arduino Mega."""
        now = time.monotonic() if now_s is None else float(now_s)
        cfg = self.configs[arm_name]
        rt = self._runtime[arm_name]
        diag = self._diagnostics[arm_name]
        delta_kin = self.delta_kin[arm_name]
        arm_kin = self.arm_kinematics[arm_name]
        link = self.arm_links.get(arm_name)

        arm_connected = bool(link and link.is_connected)
        current_q = self._get_current_arm_angles(arm_name)
        arm_pose = arm_kin.forward_kinematics(current_q, frame="local")

        # 1. Decode 6 analog channels
        adcs = list(resp.raw_adc[:6])
        while len(adcs) < 6:
            adcs.append(512)
        rt.latest_raw_adc = tuple(int(v) for v in adcs)
        rt.has_ctrl_packet = True

        theta_deg = (
            cfg.encoders[0].raw_to_deg(adcs[0]),
            cfg.encoders[1].raw_to_deg(adcs[1]),
            cfg.encoders[2].raw_to_deg(adcs[2]),
        )
        pitch_deg = cfg.encoders[3].raw_to_deg(adcs[3])
        roll_deg = cfg.encoders[4].raw_to_deg(adcs[4])
        scale_k = self._adc_to_scale(cfg, adcs[5])

        rt.latest_pitch_deg = pitch_deg
        rt.latest_roll_deg = roll_deg

        # 2. Delta FK and Jacobian condition check
        p_pen = delta_kin.forward_kinematics(theta_deg)
        kappa = delta_kin.condition_number(theta_deg) if p_pen is not None else float("inf")
        if p_pen is not None:
            rt.latest_p_pen = p_pen

        # Update common diagnostic fields immediately
        diag.packets_received += 1
        diag.arm_connected = arm_connected
        diag.enabled = cfg.enabled
        diag.raw_adc = rt.latest_raw_adc
        diag.delta_angles_deg = tuple(float(a) for a in theta_deg)
        diag.pitch_deg = pitch_deg
        diag.roll_deg = roll_deg
        diag.scale_k = scale_k
        diag.delta_xyz_mm = (float(p_pen[0]), float(p_pen[1]), float(p_pen[2])) if p_pen is not None else None
        diag.arm_xyz_mm = (float(arm_pose.x), float(arm_pose.y), float(arm_pose.z))
        diag.condition_number = kappa
        diag.op_btn_pressed = resp.op_pressed
        diag.gripper_btn_pressed = resp.gripper_pressed
        diag.clutch_active = resp.clutch_pressed

        # 3. Physical Start/End Operation button rising edge (works whether active or idle)
        if resp.op_pressed and not rt.prev_op_btn:
            if self.session_active:
                self.end_operation(now)
            else:
                self.start_operation(now)
        rt.prev_op_btn = resp.op_pressed
        diag.session_active = self.session_active

        # 4. Physical Gripper toggle rising edge
        if resp.gripper_pressed and not rt.prev_gripper_btn:
            if self.session_active and cfg.enabled:
                self.toggle_gripper(arm_name)
        rt.prev_gripper_btn = resp.gripper_pressed

        # Track clutch state transitions
        was_clutch = rt.prev_clutch
        rt.prev_clutch = resp.clutch_pressed

        if not self.session_active:
            rt.last_ctrl_time_s = now
            diag.gate_status = "Idle (press Start Operation)"
            return diag

        if not cfg.enabled:
            rt.last_ctrl_time_s = now
            diag.gate_status = "Arm teleop disabled"
            return diag

        if not arm_connected:
            rt.last_ctrl_time_s = now
            diag.gate_status = "Arm disconnected"
            return diag

        # 5. Clutch hold-to-pause + active re-zeroing while held & on release
        if resp.clutch_pressed:
            self._anchor_arm(arm_name)
            rt.last_ctrl_time_s = now
            diag.target_xyz_mm = diag.arm_xyz_mm
            diag.target_j5_deg = float(current_q[4])
            diag.target_j6_deg = float(current_q[5])
            diag.tracking_error_mm = 0.0
            diag.gate_status = "CLUTCH PAUSED (Re-zeroing)"
            return diag

        if was_clutch and not resp.clutch_pressed:
            self._anchor_arm(arm_name)
            rt.last_ctrl_time_s = now
            diag.gate_status = "Re-anchored after clutch release"
            return diag

        if not rt.anchored:
            self._anchor_arm(arm_name)
            rt.last_ctrl_time_s = now
            diag.gate_status = "Anchored home pose"
            return diag

        # 6. Validate Delta workspace & singularity before IK
        if p_pen is None:
            rt.vel_deg_s[:] = 0.0
            rt.last_ctrl_time_s = now
            diag.gate_status = "Delta FK outside workspace"
            return diag

        if kappa > cfg.max_condition_number:
            rt.vel_deg_s[:] = 0.0
            rt.last_ctrl_time_s = now
            diag.gate_status = f"Delta near singularity (k={kappa:.1f})"
            return diag

        # 7. Map Delta translation -> Arm XYZ target & Pitch/Roll -> J5/J6
        r_mat = np.asarray(cfg.r_map, dtype=float)
        target_xyz = rt.home_a_mm + scale_k * (r_mat @ (p_pen - rt.home_d_mm))
        target_j5 = rt.j5_anchor_deg + (pitch_deg - rt.pitch_anchor_deg)
        target_j6 = rt.j6_anchor_deg + (roll_deg - rt.roll_anchor_deg)

        diag.target_xyz_mm = (float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]))
        diag.target_j5_deg = float(target_j5)
        diag.target_j6_deg = float(target_j6)
        diag.tracking_error_mm = float(
            np.linalg.norm(target_xyz - np.array([arm_pose.x, arm_pose.y, arm_pose.z]))
        )

        # 8. Hybrid 4+2 IK (J5=Pitch, J6=Roll, J1..J4=Position IK)
        seed = rt.qt_prev.tolist() if rt.qt_prev is not None else list(current_q)
        ok, q_sol_list, ik_err_mm = arm_kin.solve_position_fixed_wrist(
            target_xyz,
            fixed_j5_deg=target_j5,
            fixed_j6_deg=target_j6,
            seed_joints=seed,
            frame="local",
        )
        q_sol = np.asarray(q_sol_list, dtype=float)

        if not ok and ik_err_mm > 5.0:
            rt.vel_deg_s[:] = 0.0
            rt.last_ctrl_time_s = now
            diag.gate_status = f"Arm target unreachable (err={ik_err_mm:.1f} mm)"
            return diag

        # Guard against IK branch flips on J1..J4; J5/J6 are direct wrist commands
        # smoothed downstream by the velocity/acceleration limiter.
        if rt.qt_prev is not None and float(np.max(np.abs(q_sol[:4] - rt.qt_prev[:4]))) > 35.0:
            rt.vel_deg_s[:] = 0.0
            rt.last_ctrl_time_s = now
            diag.gate_status = "Rejected large J1-J4 IK jump (>35 deg)"
            return diag

        # 9. Second-order velocity & acceleration limiter (from MATLAB controller)
        dt = 0.02 if rt.last_ctrl_time_s is None else max(0.005, min(0.1, now - rt.last_ctrl_time_s))
        rt.last_ctrl_time_s = now

        if rt.q_cmd is None:
            rt.q_cmd = np.asarray(current_q, dtype=float)
        if rt.qt_prev is None:
            rt.qt_prev = q_sol.copy()

        speed_scale = self.speed_modifier_pct / 100.0
        v_lim = np.asarray(cfg.v_lim_deg_s, dtype=float) * speed_scale
        a_lim = np.asarray(cfg.a_lim_deg_s2, dtype=float) * speed_scale
        wn = 12.0
        alpha_ff = 0.15

        vt_inst = (q_sol - rt.qt_prev) / dt
        rt.vt_filtered = (1.0 - alpha_ff) * rt.vt_filtered + alpha_ff * vt_inst
        rt.qt_prev = q_sol.copy()

        err_q = q_sol - rt.q_cmd
        abs_err = np.abs(err_q)
        # Kinematic braking envelope avoids overshoot when acceleration is clamped
        v_brake = np.sqrt(2.0 * 0.85 * a_lim * abs_err)
        v_mag = np.minimum(wn * abs_err, v_brake)
        v_des = np.clip(rt.vt_filtered + np.sign(err_q) * v_mag, -v_lim, v_lim)

        acc = np.clip((v_des - rt.vel_deg_s) / dt, -a_lim, a_lim)
        rt.vel_deg_s = np.clip(rt.vel_deg_s + acc * dt, -v_lim, v_lim)
        q_next = rt.q_cmd + rt.vel_deg_s * dt

        limits = arm_kin.params.joint_limits
        for i in range(6):
            q_next[i] = max(limits[i][0], min(limits[i][1], float(q_next[i])))
        rt.q_cmd = q_next

        # 10. Rate-throttle serial dispatch cleanly (<= 50 Hz, ignore sub-0.05 deg jitter)
        if rt.last_sent_q is not None:
            delta_sent = float(np.max(np.abs(q_next - rt.last_sent_q)))
            if delta_sent < 0.05 or (now - rt.last_tx_time_s) < 0.018:
                return diag

        cmd_speed = max(5.0, float(np.max(np.abs(rt.vel_deg_s))))
        cmd = MoveJointsCommand(
            joint_angles_deg=[float(x) for x in q_next],
            speed_deg_s=cmd_speed,
            quiet=True,
        )
        accepted, reason = self.gate.submit_command(arm_name, cmd)
        if accepted:
            rt.last_sent_q = q_next.copy()
            rt.last_tx_time_s = now
            diag.gate_status = f"Tracking ({reason})"
        else:
            # Prevent integrator windup if gate stops or locks motion
            rt.q_cmd = np.asarray(current_q, dtype=float)
            rt.vel_deg_s[:] = 0.0
            rt.vt_filtered[:] = 0.0
            diag.gate_status = f"Blocked: {reason}"

        return diag

    # ------------------------------------------------------------------
    # Internal Helpers
    # ------------------------------------------------------------------

    def _get_current_arm_angles(self, arm_name: str) -> List[float]:
        link = self.arm_links.get(arm_name)
        angles = list(getattr(link, "current_angles", [0.0] * 6))[:6] if link else [0.0] * 6
        while len(angles) < 6:
            angles.append(0.0)
        return angles

    def _anchor_arm(self, arm_name: str) -> bool:
        rt = self._runtime.get(arm_name)
        cfg = self.configs.get(arm_name)
        arm_kin = self.arm_kinematics.get(arm_name)
        if rt is None or cfg is None or arm_kin is None:
            return False

        current_q = self._get_current_arm_angles(arm_name)
        arm_pose = arm_kin.forward_kinematics(current_q, frame="local")

        rt.home_a_mm = np.array([arm_pose.x, arm_pose.y, arm_pose.z], dtype=float)
        if rt.latest_p_pen is not None:
            rt.home_d_mm = rt.latest_p_pen.copy()
        else:
            rt.home_d_mm = np.asarray(cfg.delta_params.home_d, dtype=float).copy()

        rt.pitch_anchor_deg = rt.latest_pitch_deg
        rt.roll_anchor_deg = rt.latest_roll_deg
        rt.j5_anchor_deg = float(current_q[4])
        rt.j6_anchor_deg = float(current_q[5])
        rt.q_cmd = np.asarray(current_q, dtype=float)
        rt.qt_prev = rt.q_cmd.copy()
        rt.vel_deg_s[:] = 0.0
        rt.vt_filtered[:] = 0.0
        rt.anchored = True
        return True

    @staticmethod
    def _adc_to_scale(cfg: ArmTeleopConfig, adc_val: int) -> float:
        denom = max(1.0, cfg.scale_adc_max - cfg.scale_adc_min)
        norm = max(0.0, min(1.0, (float(adc_val) - cfg.scale_adc_min) / denom))
        if cfg.scale_invert:
            norm = 1.0 - norm
        return cfg.scale_min + norm * (cfg.scale_max - cfg.scale_min)
