"""Dual Delta-Pen Teleoperation Panel Widget.

Provides UI controls and live diagnostics for driving Arm A and Arm B using
two passive handheld Delta-Pen controllers wired to their Arduino Megas:
- Start Operation / End Operation controls + live HH:MM:SS duration timer
- Global Speed Modifier (10% - 100%) & Set Home / Zero Rest calibration
- Per-arm Enable toggle, Gripper Close Target (%) control & toggle button
- Live pen telemetry (Scale K, Pitch->J5, Roll->J6, Clutch/Button pills)
- Live Delta FK / Arm Target XYZ / Tracking Error / Jacobian κ(J) / Gate status
"""

from __future__ import annotations

import logging
from typing import Dict, Optional

from PySide6.QtCore import QTimer, Qt
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSlider,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.protocol import DeltaControllerResponse, MoveJointsCommand

SUTURING_POSITION_DEG = [0.0, -45.0, 110.0, 0.0, 20.0, 0.0]
from app.core.storage import (
    TeleopOperationRecord,
    append_teleop_operation,
    clear_teleop_operations,
    load_teleop_config,
    load_teleop_operations,
    save_teleop_config,
)
from app.core.teleop import DualDeltaTeleopController, TeleopArmDiagnostics
from app.ui.theme import DARK_BUTTON_BG, DARK_CARD_BG, DARK_PANEL_BG

logger = logging.getLogger(__name__)


def _format_duration(seconds: float) -> str:
    total = max(0, int(seconds))
    hrs, rem = divmod(total, 3600)
    mins, secs = divmod(rem, 60)
    return f"{hrs:02d}:{mins:02d}:{secs:02d}"


def _set_label_if_changed(label: QLabel, text: str) -> None:
    if label.text() != text:
        label.setText(text)


def _pill_style(active: bool, active_bg: str, active_fg: str) -> str:
    if active:
        return (
            f"background-color: {active_bg}; color: {active_fg}; "
            f"border: 1px solid {active_fg}; border-radius: 5px; "
            f"padding: 3px 8px; font-weight: 700; font-size: 11px;"
        )
    return (
        "background-color: #252936; color: #718096; "
        "border: 1px solid #3a4256; border-radius: 5px; "
        "padding: 3px 8px; font-weight: 600; font-size: 11px;"
    )


class ArmTeleopCard(QGroupBox):
    """Per-arm control and telemetry card inside DeltaTeleopPanel."""

    def __init__(
        self,
        arm_name: str,
        controller: DualDeltaTeleopController,
        on_save_config,
        parent: Optional[QWidget] = None,
    ) -> None:
        title = "Arm A (Left) — Delta Controller" if arm_name == "arm_a" else "Arm B (Right) — Delta Controller"
        super().__init__(title, parent)
        self.arm_name = arm_name
        self.controller = controller
        self._on_save_config = on_save_config

        self.setStyleSheet(
            f"QGroupBox {{ background-color: {DARK_PANEL_BG}; border: 1px solid #2d3748; "
            f"border-radius: 8px; margin-top: 12px; padding-top: 12px; font-weight: 700; color: #90cdf4; }}"
            "QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; }"
        )

        root = QVBoxLayout(self)
        root.setSpacing(10)

        # 1. Header controls: Enable checkbox only (zeroing handled actively by pen Clutch)
        hdr = QHBoxLayout()
        self.enable_cb = QCheckBox("Enable Teleop")
        self.enable_cb.setChecked(controller.configs[arm_name].enabled)
        self.enable_cb.toggled.connect(lambda checked: self.controller.set_arm_enabled(self.arm_name, checked))
        hdr.addWidget(self.enable_cb)
        hdr.addStretch()

        clutch_hint = QLabel("Zero / Re-anchor: Pen Clutch")
        clutch_hint.setStyleSheet("color: #718096; font-size: 11px; font-weight: 600;")
        hdr.addWidget(clutch_hint)
        root.addLayout(hdr)

        # 2. Gripper Close Target (%) configuration (toggled via pen Gripper button)
        grip_box = QFrame()
        grip_box.setStyleSheet(f"background-color: {DARK_CARD_BG}; border: 1px solid #2a3142; border-radius: 6px;")
        grip_layout = QVBoxLayout(grip_box)
        grip_layout.setContentsMargins(10, 8, 10, 8)
        grip_layout.setSpacing(6)

        grip_top = QHBoxLayout()
        grip_top.addWidget(QLabel("Gripper Close Target (% open when closed):"))
        grip_top.addStretch()
        self.gripper_state_badge = QLabel("OPEN (100%)")
        self.gripper_state_badge.setStyleSheet(_pill_style(False, "#1c4532", "#68d391"))
        grip_top.addWidget(self.gripper_state_badge)
        grip_layout.addLayout(grip_top)

        grip_ctrl = QHBoxLayout()
        self.close_target_slider = QSlider(Qt.Horizontal)
        self.close_target_slider.setRange(0, 100)
        initial_close = controller.configs[arm_name].gripper_close_target_pct
        self.close_target_slider.setValue(initial_close)

        self.close_target_spin = QSpinBox()
        self.close_target_spin.setRange(0, 100)
        self.close_target_spin.setSuffix("%")
        self.close_target_spin.setValue(initial_close)

        self.close_target_slider.valueChanged.connect(self._on_close_target_slider)
        self.close_target_spin.valueChanged.connect(self._on_close_target_spin)

        grip_ctrl.addWidget(self.close_target_slider, stretch=1)
        grip_ctrl.addWidget(self.close_target_spin)
        grip_layout.addLayout(grip_ctrl)
        root.addWidget(grip_box)

        # 3. Pen Controls & Wrist Mapping
        pen_box = QFrame()
        pen_box.setStyleSheet(f"background-color: {DARK_CARD_BG}; border: 1px solid #2a3142; border-radius: 6px;")
        pen_layout = QVBoxLayout(pen_box)
        pen_layout.setContentsMargins(10, 8, 10, 8)
        pen_layout.setSpacing(6)

        readout_row = QHBoxLayout()
        self.scale_label = QLabel("Scale K: 1.00x")
        self.scale_label.setStyleSheet("color: #63b3ed; font-weight: 700;")
        self.pitch_j5_label = QLabel("Pitch → J5: 0.0°")
        self.roll_j6_label = QLabel("Roll → J6: 0.0°")
        readout_row.addWidget(self.scale_label)
        readout_row.addStretch()
        readout_row.addWidget(self.pitch_j5_label)
        readout_row.addStretch()
        readout_row.addWidget(self.roll_j6_label)
        pen_layout.addLayout(readout_row)

        pills_row = QHBoxLayout()
        self.clutch_pill = QLabel("CLUTCH: FREE")
        self.grip_btn_pill = QLabel("GRIP BTN")
        self.op_btn_pill = QLabel("OP BTN")
        for pill in (self.clutch_pill, self.grip_btn_pill, self.op_btn_pill):
            pill.setAlignment(Qt.AlignCenter)
            pill.setStyleSheet(_pill_style(False, "#744210", "#ecc94b"))
            pills_row.addWidget(pill)
        pen_layout.addLayout(pills_row)
        root.addWidget(pen_box)

        # 4. Kinematics & Gate Diagnostics Grid
        diag_box = QFrame()
        diag_box.setStyleSheet(f"background-color: {DARK_CARD_BG}; border: 1px solid #2a3142; border-radius: 6px;")
        grid = QGridLayout(diag_box)
        grid.setContentsMargins(10, 8, 10, 8)
        grid.setSpacing(6)

        self.delta_xyz_label = QLabel("--")
        self.target_xyz_label = QLabel("--")
        self.err_label = QLabel("0.0 mm")
        self.kappa_label = QLabel("--")
        self.gate_label = QLabel("Idle")
        self.gate_label.setWordWrap(True)

        grid.addWidget(QLabel("Delta Pen XYZ:"), 0, 0)
        grid.addWidget(self.delta_xyz_label, 0, 1)
        grid.addWidget(QLabel("Arm Target XYZ:"), 1, 0)
        grid.addWidget(self.target_xyz_label, 1, 1)
        grid.addWidget(QLabel("Tracking Error:"), 2, 0)
        grid.addWidget(self.err_label, 2, 1)
        grid.addWidget(QLabel("Delta κ(J):"), 3, 0)
        grid.addWidget(self.kappa_label, 3, 1)
        grid.addWidget(QLabel("Gate / Safety:"), 4, 0)
        grid.addWidget(self.gate_label, 4, 1)
        root.addWidget(diag_box)

        # 5. Collapsible Raw ADC & Zero Calibration Drawer
        self.calib_toggle_btn = QPushButton("▸ Calibration & Raw ADCs")
        self.calib_toggle_btn.setCheckable(True)
        self.calib_toggle_btn.setStyleSheet(
            f"background-color: {DARK_BUTTON_BG}; color: #cbd5e0; border-radius: 5px; "
            f"padding: 4px 8px; text-align: left; font-weight: 600;"
        )
        self.calib_toggle_btn.toggled.connect(self._toggle_calib_drawer)
        root.addWidget(self.calib_toggle_btn)

        self.calib_drawer = QFrame()
        self.calib_drawer.setVisible(False)
        self.calib_drawer.setStyleSheet(f"background-color: {DARK_CARD_BG}; border: 1px solid #2a3142; border-radius: 6px;")
        calib_layout = QVBoxLayout(self.calib_drawer)
        calib_layout.setContentsMargins(10, 8, 10, 8)

        self.raw_adc_label = QLabel("ADCs [θ1, θ2, θ3, Pitch, Roll, Scale]: 512, 512, 512, 512, 512, 512")
        self.raw_adc_label.setStyleSheet("font-family: monospace; font-size: 11px; color: #a0aec0;")
        self.raw_adc_label.setWordWrap(True)
        calib_layout.addWidget(self.raw_adc_label)

        calib_btns = QHBoxLayout()
        self.capture_zero_btn = QPushButton("Zero Encoder ADCs")
        self.capture_zero_btn.clicked.connect(lambda: self.controller.capture_encoder_zeros(self.arm_name))
        self.save_cfg_btn = QPushButton("Save Config")
        self.save_cfg_btn.clicked.connect(self._on_save_config)
        calib_btns.addWidget(self.capture_zero_btn)
        calib_btns.addWidget(self.save_cfg_btn)
        calib_layout.addLayout(calib_btns)
        root.addWidget(self.calib_drawer)

    def _on_close_target_slider(self, val: int) -> None:
        if self.close_target_spin.value() != val:
            self.close_target_spin.blockSignals(True)
            self.close_target_spin.setValue(val)
            self.close_target_spin.blockSignals(False)
        self.controller.set_gripper_close_target(self.arm_name, val)

    def _on_close_target_spin(self, val: int) -> None:
        if self.close_target_slider.value() != val:
            self.close_target_slider.blockSignals(True)
            self.close_target_slider.setValue(val)
            self.close_target_slider.blockSignals(False)
        self.controller.set_gripper_close_target(self.arm_name, val)

    def _toggle_calib_drawer(self, checked: bool) -> None:
        self.calib_drawer.setVisible(checked)
        self.calib_toggle_btn.setText("▾ Calibration & Raw ADCs" if checked else "▸ Calibration & Raw ADCs")

    def update_diagnostics(self, diag: TeleopArmDiagnostics) -> None:
        """Update card readouts cleanly from a TeleopArmDiagnostics snapshot."""
        _set_label_if_changed(self.scale_label, f"Scale K: {diag.scale_k:.2f}x")
        _set_label_if_changed(self.pitch_j5_label, f"Pitch → J5: {diag.target_j5_deg:.1f}°")
        _set_label_if_changed(self.roll_j6_label, f"Roll → J6: {diag.target_j6_deg:.1f}°")

        grip_text = (
            f"CLOSED ({diag.gripper_target_pct}%)"
            if diag.gripper_closed
            else f"OPEN ({diag.gripper_target_pct}%)"
        )
        _set_label_if_changed(self.gripper_state_badge, grip_text)
        self.gripper_state_badge.setStyleSheet(
            _pill_style(diag.gripper_closed, "#2b6cb0", "#90cdf4")
            if diag.gripper_closed
            else _pill_style(True, "#1c4532", "#68d391")
        )

        _set_label_if_changed(self.clutch_pill, "CLUTCH: PAUSED" if diag.clutch_active else "CLUTCH: FREE")
        self.clutch_pill.setStyleSheet(_pill_style(diag.clutch_active, "#744210", "#ecc94b"))
        self.grip_btn_pill.setStyleSheet(_pill_style(diag.gripper_btn_pressed, "#2b6cb0", "#90cdf4"))
        self.op_btn_pill.setStyleSheet(_pill_style(diag.op_btn_pressed, "#1c4532", "#68d391"))

        if diag.delta_xyz_mm is not None:
            _set_label_if_changed(
                self.delta_xyz_label,
                f"({diag.delta_xyz_mm[0]:.1f}, {diag.delta_xyz_mm[1]:.1f}, {diag.delta_xyz_mm[2]:.1f}) mm",
            )
        else:
            _set_label_if_changed(self.delta_xyz_label, "--")

        if diag.target_xyz_mm is not None:
            _set_label_if_changed(
                self.target_xyz_label,
                f"({diag.target_xyz_mm[0]:.1f}, {diag.target_xyz_mm[1]:.1f}, {diag.target_xyz_mm[2]:.1f}) mm",
            )
        else:
            _set_label_if_changed(self.target_xyz_label, "--")

        _set_label_if_changed(self.err_label, f"{diag.tracking_error_mm:.2f} mm")
        if diag.condition_number == float("inf"):
            _set_label_if_changed(self.kappa_label, "∞ (Out of workspace)")
        else:
            status_k = "OK" if diag.condition_number <= 30.0 else "HIGH"
            _set_label_if_changed(self.kappa_label, f"{diag.condition_number:.1f} ({status_k})")

        _set_label_if_changed(self.gate_label, diag.gate_status)
        adc_str = ", ".join(str(v) for v in diag.raw_adc)
        _set_label_if_changed(self.raw_adc_label, f"ADCs [θ1, θ2, θ3, Pitch, Roll, Scale]: {adc_str}")


class DeltaTeleopPanel(QWidget):
    """Main dual-arm Delta-Pen teleoperation workspace."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        controller: Optional[DualDeltaTeleopController] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links
        self._persist_history = controller is None
        if controller is None:
            teleop_cfg = load_teleop_config()
            self.controller = DualDeltaTeleopController(
                gate=gate,
                arm_links=arm_links,
                teleop_config=teleop_cfg,
            )
            self.controller.operation_history = load_teleop_operations()
        else:
            self.controller = controller
        self._persisted_ops_count = len(self.controller.operation_history)
        self._rendered_history_count = -1

        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        # 1. Top Shared Operation Session & Global Settings Bar
        session_bar = QFrame()
        session_bar.setStyleSheet(
            f"background-color: {DARK_PANEL_BG}; border: 1px solid #2d3748; border-radius: 8px;"
        )
        bar_layout = QVBoxLayout(session_bar)
        bar_layout.setContentsMargins(12, 10, 12, 10)
        bar_layout.setSpacing(8)

        top_row = QHBoxLayout()
        self.start_btn = QPushButton("Start Operation")
        self.start_btn.setStyleSheet(
            "background-color: #2f855a; color: white; font-weight: 700; "
            "font-size: 13px; border-radius: 6px; padding: 8px 16px;"
        )
        self.start_btn.clicked.connect(self._on_start_operation)

        self.end_btn = QPushButton("End Operation")
        self.end_btn.setStyleSheet(
            "background-color: #c53030; color: white; font-weight: 700; "
            "font-size: 13px; border-radius: 6px; padding: 8px 16px;"
        )
        self.end_btn.clicked.connect(self._on_end_operation)

        self.suturing_pos_btn = QPushButton("Go to Suturing Position")
        self.suturing_pos_btn.setToolTip(
            "Move enabled arms to suturing posture [J1: 0°, J2: -45°, J3: +110°, J4: 0°, J5: +20°, J6: 0°]"
        )
        self.suturing_pos_btn.setStyleSheet(
            "background-color: #2b6cb0; color: white; font-weight: 700; "
            "font-size: 13px; border-radius: 6px; padding: 8px 16px;"
        )
        self.suturing_pos_btn.clicked.connect(self._on_go_suturing_position)

        self.session_badge = QLabel("IDLE")
        self.session_badge.setAlignment(Qt.AlignCenter)
        self.session_badge.setMinimumWidth(110)
        self.session_badge.setStyleSheet(_pill_style(False, "#1c4532", "#68d391"))

        timer_title = QLabel("Operation Time:")
        timer_title.setStyleSheet("color: #a0aec0; font-weight: 600;")
        self.timer_label = QLabel("00:00:00")
        self.timer_label.setStyleSheet(
            "font-family: monospace; font-size: 20px; font-weight: 800; color: #63b3ed; "
            "background-color: #12151e; border: 1px solid #2d3748; border-radius: 6px; padding: 4px 12px;"
        )

        top_row.addWidget(self.start_btn)
        top_row.addWidget(self.end_btn)
        top_row.addWidget(self.suturing_pos_btn)
        top_row.addWidget(self.session_badge)
        top_row.addStretch()
        top_row.addWidget(timer_title)
        top_row.addWidget(self.timer_label)
        bar_layout.addLayout(top_row)

        # Arm Speed Response Row (% scale + actual arm deg/s speed limit)
        speed_row = QHBoxLayout()
        self._max_arm_speed_deg_s = float(max(self.controller.configs["arm_a"].v_lim_deg_s))
        speed_lbl = QLabel("Arm Speed Response:")
        speed_lbl.setStyleSheet("color: #cbd5e0; font-weight: 600;")
        speed_lbl.setToolTip(
            "Controls how fast the robot arm steppers respond to Delta pen movement "
            "(the Delta controller is passive and has no motors)."
        )
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(10, 100)
        init_speed = int(round(self.controller.speed_modifier_pct))
        self.speed_slider.setValue(init_speed)

        self.speed_deg_spin = QDoubleSpinBox()
        self.speed_deg_spin.setDecimals(1)
        self.speed_deg_spin.setSingleStep(1.0)
        self.speed_deg_spin.setRange(0.1 * self._max_arm_speed_deg_s, self._max_arm_speed_deg_s)
        self.speed_deg_spin.setSuffix(" °/s")
        self.speed_deg_spin.setValue((init_speed / 100.0) * self._max_arm_speed_deg_s)
        self.speed_deg_spin.setToolTip("Effective arm max joint response speed (degrees per second)")

        self.speed_spin = QSpinBox()
        self.speed_spin.setRange(10, 100)
        self.speed_spin.setSuffix("%")
        self.speed_spin.setValue(init_speed)

        self.speed_slider.valueChanged.connect(self._on_speed_slider)
        self.speed_spin.valueChanged.connect(self._on_speed_spin)
        self.speed_deg_spin.valueChanged.connect(self._on_speed_deg_spin)

        speed_row.addWidget(speed_lbl)
        speed_row.addWidget(self.speed_slider, stretch=1)
        speed_row.addWidget(self.speed_deg_spin)
        speed_row.addWidget(self.speed_spin)
        bar_layout.addLayout(speed_row)
        root.addWidget(session_bar)

        # 2. Dual Arm Control Columns
        arms_row = QHBoxLayout()
        arms_row.setSpacing(12)
        self.arm_cards: Dict[str, ArmTeleopCard] = {}
        for arm_name in ("arm_a", "arm_b"):
            card = ArmTeleopCard(
                arm_name=arm_name,
                controller=self.controller,
                on_save_config=self._save_config,
                parent=self,
            )
            self.arm_cards[arm_name] = card
            arms_row.addWidget(card, stretch=1)
        root.addLayout(arms_row)

        # 3. Collapsible Operation History Drawer (bottom)
        self.history_toggle_btn = QPushButton("▸ Operation History (0 Operations)")
        self.history_toggle_btn.setCheckable(True)
        self.history_toggle_btn.setStyleSheet(
            f"background-color: {DARK_PANEL_BG}; color: #cbd5e0; border: 1px solid #2d3748; "
            f"border-radius: 6px; padding: 7px 12px; text-align: left; font-weight: 700;"
        )
        self.history_toggle_btn.toggled.connect(self._toggle_history_drawer)
        root.addWidget(self.history_toggle_btn)

        self.history_drawer = QFrame()
        self.history_drawer.setVisible(False)
        self.history_drawer.setStyleSheet(
            f"background-color: {DARK_PANEL_BG}; border: 1px solid #2d3748; border-radius: 8px;"
        )
        hist_layout = QVBoxLayout(self.history_drawer)
        hist_layout.setContentsMargins(10, 8, 10, 10)
        hist_layout.setSpacing(8)

        hist_hdr = QHBoxLayout()
        self.history_summary_label = QLabel("Total Operations: 0   |   Total Duration: 00:00:00")
        self.history_summary_label.setStyleSheet("color: #90cdf4; font-weight: 700;")
        self.clear_history_btn = QPushButton("Clear History")
        self.clear_history_btn.setStyleSheet(
            f"background-color: {DARK_BUTTON_BG}; color: #f56565; border-radius: 5px; "
            f"padding: 4px 10px; font-weight: 600;"
        )
        self.clear_history_btn.clicked.connect(self._on_clear_history)
        hist_hdr.addWidget(self.history_summary_label)
        hist_hdr.addStretch()
        hist_hdr.addWidget(self.clear_history_btn)
        hist_layout.addLayout(hist_hdr)

        self.history_table = QTableWidget(0, 4)
        self.history_table.setHorizontalHeaderLabels(["#", "Date", "Start – End Time", "Duration"])
        self.history_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.history_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.history_table.setAlternatingRowColors(True)
        self.history_table.verticalHeader().setVisible(False)
        self.history_table.setMinimumHeight(160)
        self.history_table.setStyleSheet(
            f"QTableWidget {{ background-color: {DARK_CARD_BG}; alternate-background-color: #191d29; "
            f"color: #e2e8f0; border: 1px solid #2a3142; gridline-color: #2a3142; font-size: 12px; }}"
            "QHeaderView::section { background-color: #1f2433; color: #a0aec0; font-weight: 700; "
            "border: none; border-bottom: 1px solid #2d3748; padding: 5px; }"
        )
        hdr_view = self.history_table.horizontalHeader()
        hdr_view.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        hdr_view.setSectionResizeMode(1, QHeaderView.Stretch)
        hdr_view.setSectionResizeMode(2, QHeaderView.Stretch)
        hdr_view.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        hist_layout.addWidget(self.history_table)
        root.addWidget(self.history_drawer)

        root.addStretch()

        # 4. 10 Hz Timer for live operation clock & session state refresh
        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(100)
        self._ui_timer.timeout.connect(self.refresh_ui)
        self._ui_timer.start()

        self.refresh_ui()

    def _on_start_operation(self) -> None:
        self.controller.start_operation()
        self.refresh_ui()

    def _on_end_operation(self) -> None:
        self.controller.end_operation()
        self.refresh_ui()

    def _on_go_suturing_position(self) -> None:
        """Move all enabled arms safely and synchronously through CommandGate to SUTURING_POSITION_DEG."""
        speed_pct = float(self.controller.speed_modifier_pct)
        speed_deg_s = max(5.0, float(self.speed_deg_spin.value())) if hasattr(self, "speed_deg_spin") else 30.0
        target = list(SUTURING_POSITION_DEG)
        targets_dict = {i + 1: target[i] for i in range(6)}

        arm_commands = {}
        for arm_name in ("arm_a", "arm_b"):
            cfg = self.controller.configs.get(arm_name)
            if cfg is not None and not cfg.enabled:
                continue
            arm_commands[arm_name] = MoveJointsCommand(
                joint_angles_deg=list(target),
                targets_dict=dict(targets_dict),
                speed_pct=speed_pct,
                speed_deg_s=speed_deg_s,
            )

        if not arm_commands:
            return

        if hasattr(self.gate, "submit_synchronized_commands"):
            results = self.gate.submit_synchronized_commands(arm_commands)
        else:
            results = {arm: self.gate.submit_command(arm, cmd) for arm, cmd in arm_commands.items()}

        for arm_name, (ok, msg) in results.items():
            card = self.arm_cards.get(arm_name)
            if card is not None:
                _set_label_if_changed(
                    card.gate_label,
                    "Moving to Suturing Position" if ok else f"Blocked: {msg}",
                )

    def _toggle_history_drawer(self, checked: bool) -> None:
        self.history_drawer.setVisible(checked)
        self._update_history_toggle_text()

    def _on_clear_history(self) -> None:
        self.controller.clear_operation_history()
        self._persisted_ops_count = 0
        self._rendered_history_count = -1
        if self._persist_history:
            try:
                clear_teleop_operations()
            except Exception as exc:
                logger.error(f"[DeltaTeleopPanel] Failed to clear teleop history: {exc}")
        self._populate_history_table()

    def _update_history_toggle_text(self) -> None:
        count = len(self.controller.operation_history)
        noun = "Operation" if count == 1 else "Operations"
        arrow = "▾" if self.history_toggle_btn.isChecked() else "▸"
        text = f"{arrow} Operation History ({count} {noun})"
        if self.history_toggle_btn.text() != text:
            self.history_toggle_btn.setText(text)

    def _sync_history(self) -> None:
        history = self.controller.operation_history
        if self._persist_history and len(history) > self._persisted_ops_count:
            for rec in history[self._persisted_ops_count:]:
                try:
                    append_teleop_operation(rec)
                except Exception as exc:
                    logger.error(f"[DeltaTeleopPanel] Failed to append teleop operation: {exc}")
            self._persisted_ops_count = len(history)
        if len(history) != self._rendered_history_count:
            self._populate_history_table()

    def _populate_history_table(self) -> None:
        history = self.controller.operation_history
        self._rendered_history_count = len(history)
        total_dur = self.controller.get_total_operations_duration_s()

        self._update_history_toggle_text()
        _set_label_if_changed(
            self.history_summary_label,
            f"Total Operations: {len(history)}   |   Total Duration: {_format_duration(total_dur)}",
        )

        # Render newest completed operations first
        self.history_table.setRowCount(len(history))
        for row_idx, rec in enumerate(reversed(history)):
            start_parts = rec.started_at.split(" ", 1)
            end_parts = rec.ended_at.split(" ", 1)
            date_str = start_parts[0] if start_parts else rec.started_at
            start_time = start_parts[1] if len(start_parts) > 1 else rec.started_at
            end_time = end_parts[1] if len(end_parts) > 1 else rec.ended_at
            dur_str = f"{_format_duration(rec.duration_seconds)} ({rec.duration_seconds:.1f}s)"

            items = [
                f"#{rec.operation_number}",
                date_str,
                f"{start_time} – {end_time}",
                dur_str,
            ]
            for col_idx, val in enumerate(items):
                item = QTableWidgetItem(val)
                item.setTextAlignment(Qt.AlignCenter if col_idx in (0, 3) else Qt.AlignVCenter | Qt.AlignLeft)
                self.history_table.setItem(row_idx, col_idx, item)

    def _sync_speed_controls(self, pct: float, source: str) -> None:
        clamped_pct = max(10.0, min(100.0, float(pct)))
        pct_int = int(round(clamped_pct))
        deg_val = (clamped_pct / 100.0) * self._max_arm_speed_deg_s

        if source != "slider" and self.speed_slider.value() != pct_int:
            self.speed_slider.blockSignals(True)
            self.speed_slider.setValue(pct_int)
            self.speed_slider.blockSignals(False)
        if source != "spin" and self.speed_spin.value() != pct_int:
            self.speed_spin.blockSignals(True)
            self.speed_spin.setValue(pct_int)
            self.speed_spin.blockSignals(False)
        if source != "deg" and abs(self.speed_deg_spin.value() - deg_val) > 0.05:
            self.speed_deg_spin.blockSignals(True)
            self.speed_deg_spin.setValue(deg_val)
            self.speed_deg_spin.blockSignals(False)

        self.controller.set_speed_modifier(clamped_pct)

    def _on_speed_slider(self, val: int) -> None:
        self._sync_speed_controls(float(val), source="slider")

    def _on_speed_spin(self, val: int) -> None:
        self._sync_speed_controls(float(val), source="spin")

    def _on_speed_deg_spin(self, deg_s: float) -> None:
        pct = (float(deg_s) / self._max_arm_speed_deg_s) * 100.0 if self._max_arm_speed_deg_s > 0 else 60.0
        self._sync_speed_controls(pct, source="deg")

    def _save_config(self) -> None:
        try:
            save_teleop_config(self.controller.export_config())
        except Exception as exc:
            logger.error(f"[DeltaTeleopPanel] Failed to save teleop config: {exc}")

    def on_controller_telemetry(self, arm_name: str, response: DeltaControllerResponse) -> None:
        """Receive hardware CTRL packet for arm_name and refresh card diagnostics."""
        if arm_name not in self.arm_cards:
            return
        diag = self.controller.on_controller_telemetry(arm_name, response)
        self.arm_cards[arm_name].update_diagnostics(diag)
        self._refresh_session_header()

    def _refresh_session_header(self) -> None:
        self._sync_history()
        elapsed = self.controller.get_elapsed_seconds()
        _set_label_if_changed(self.timer_label, _format_duration(elapsed))

        active = self.controller.session_active
        self.start_btn.setEnabled(not active)
        self.end_btn.setEnabled(active)

        if self.gate.is_estop_active:
            _set_label_if_changed(self.session_badge, "E-STOP LOCKED")
            self.session_badge.setStyleSheet(_pill_style(True, "#742a2a", "#f56565"))
        elif active:
            any_clutch = any(
                self.controller.get_diagnostics(a).clutch_active for a in ("arm_a", "arm_b")
            )
            if any_clutch:
                _set_label_if_changed(self.session_badge, "CLUTCH PAUSED")
                self.session_badge.setStyleSheet(_pill_style(True, "#744210", "#ecc94b"))
            else:
                _set_label_if_changed(self.session_badge, "RUNNING")
                self.session_badge.setStyleSheet(_pill_style(True, "#1c4532", "#68d391"))
        else:
            _set_label_if_changed(self.session_badge, "IDLE")
            self.session_badge.setStyleSheet(_pill_style(False, "#1c4532", "#68d391"))

    def refresh_ui(self) -> None:
        self._refresh_session_header()
        for arm_name, card in self.arm_cards.items():
            card.update_diagnostics(self.controller.get_diagnostics(arm_name))
