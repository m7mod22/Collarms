"""Main application shell window for Dual Robotic Arm Control System.

Architectural Rules:
- UI thread stays responsive: zero slow I/O, serial reads, or blocking loops.
- Receives telemetry and safety updates exclusively via Qt Signals.
- Communicates user intent back to core via CommandGate (never touching serial directly).
- Hosts persistent Emergency Stop, connection status indicators, and mode pages.
"""

from __future__ import annotations

import logging
from typing import Dict, Optional

from PySide6.QtCore import QObject, Qt, Signal, Slot
from PySide6.QtWidgets import (
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QSlider,
    QSplitter,
    QStatusBar,
    QTabWidget,
    QToolBar,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate, SafetyState
from app.core.protocol import (
    ArmState,
    JogCommand,
    MoveJointsCommand,
    PositionResponse,
    ResponseType,
    StatusResponse,
    StopCommand,
)

logger = logging.getLogger(__name__)


class BridgeSignals(QObject):
    """Thread-safe Qt signal bridge between background backend threads and UI widgets."""
    safety_changed = Signal(str, bool, float)  # safety_state, estop_active, min_dist_mm
    telemetry_received = Signal(str, object)   # arm_name, ResponseType
    log_emitted = Signal(str)                  # message text


class MainWindow(QMainWindow):
    """Main application shell."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links

        self.signals = BridgeSignals()
        self._init_backend_hooks()

        self.setWindowTitle("Dual Robotic Arm Controller")
        self.resize(1280, 800)
        self.setMinimumSize(1024, 680)

        self._build_ui()
        self._connect_signals()

    # --------------------------------------------------------------------------
    # Backend Bridge Wiring
    # --------------------------------------------------------------------------

    def _init_backend_hooks(self) -> None:
        """Connect gate and arm link callbacks to Qt signals."""
        def on_gate_change(state: SafetyState, estop: bool, min_dist: float) -> None:
            self.signals.safety_changed.emit(state.value, estop, min_dist)

        self.gate.add_listener(on_gate_change)

        for arm_name, link in self.arm_links.items():
            def make_handler(name: str):
                return lambda resp: self.signals.telemetry_received.emit(name, resp)
            link.add_listener(make_handler(arm_name))

    # --------------------------------------------------------------------------
    # UI Layout Construction
    # --------------------------------------------------------------------------

    def _build_ui(self) -> None:
        # Central Widget & Main Splitter
        main_widget = QWidget(self)
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout(main_widget)
        main_layout.setContentsMargins(12, 8, 12, 8)
        main_layout.setSpacing(8)

        # 1. Top Header Toolbar
        self._build_toolbar()

        # 2. Splitter: Top is Modes, Bottom is Terminal / Log
        splitter = QSplitter(Qt.Vertical)
        main_layout.addWidget(splitter)

        # 3. Mode Tabs
        self.mode_tabs = QTabWidget()
        self._build_mode_tabs()
        splitter.addWidget(self.mode_tabs)

        # 4. Bottom Terminal / Status Console
        terminal_container = QWidget()
        term_layout = QVBoxLayout(terminal_container)
        term_layout.setContentsMargins(0, 4, 0, 0)
        term_label = QLabel("Serial & Motion Activity Log")
        term_label.setStyleSheet("font-weight: 700; color: #94a3b8; font-size: 11px;")
        term_layout.addWidget(term_label)

        self.terminal_view = QPlainTextEdit()
        self.terminal_view.setObjectName("terminalView")
        self.terminal_view.setReadOnly(True)
        self.terminal_view.setMaximumBlockCount(500)
        term_layout.addWidget(self.terminal_view)

        splitter.addWidget(terminal_container)
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 1)

        # 5. Status Bar
        self._build_status_bar()

    def _build_toolbar(self) -> None:
        toolbar = QToolBar("Safety and Connection Toolbar", self)
        toolbar.setMovable(False)
        self.addToolBar(toolbar)

        # E-STOP Button
        self.estop_btn = QPushButton("EMERGENCY STOP")
        self.estop_btn.setObjectName("estopButton")
        self.estop_btn.setCheckable(True)
        toolbar.addWidget(self.estop_btn)

        toolbar.addSeparator()

        # Active Arm Selector
        toolbar.addWidget(QLabel("Target Arm:"))
        self.arm_selector = QComboBox()
        self.arm_selector.addItems(["Both Arms", "Arm A", "Arm B"])
        toolbar.addWidget(self.arm_selector)

        toolbar.addSeparator()

        # Safety State Badge
        toolbar.addWidget(QLabel("Safety State:"))
        self.safety_badge = QLabel("SAFE")
        self.safety_badge.setObjectName("safetyBadgeSafe")
        toolbar.addWidget(self.safety_badge)

        # Min Distance Readout
        self.min_dist_label = QLabel("Min Distance: > 500 mm")
        self.min_dist_label.setStyleSheet("font-weight: 600; color: #cbd5e0; margin-left: 8px;")
        toolbar.addWidget(self.min_dist_label)

        toolbar.addSeparator()

        # Link Connection Badges
        self.arm_a_status = QLabel("Arm A: Connected")
        self.arm_a_status.setStyleSheet("color: #68d391; font-weight: 600; margin-left: 6px;")
        toolbar.addWidget(self.arm_a_status)

        self.arm_b_status = QLabel("Arm B: Connected")
        self.arm_b_status.setStyleSheet("color: #68d391; font-weight: 600; margin-left: 6px;")
        toolbar.addWidget(self.arm_b_status)

    def _build_mode_tabs(self) -> None:
        """Create tab views for each of the 6 application modes."""
        self.mode_tabs.addTab(self._create_manual_mode_widget(), "Manual Jog")
        self.mode_tabs.addTab(self._create_placeholder_mode("Setup Mode", "Hardware calibration, serial ports, limits & cell layout."), "Setup")
        self.mode_tabs.addTab(self._create_placeholder_mode("Teach Mode", "Saved points table, point-to-point teaching & arm handoffs."), "Teach")
        self.mode_tabs.addTab(self._create_placeholder_mode("Program Mode", "Two-lane graphical block editor (MoveJ, MoveL, Gripper, Sync)."), "Program")
        self.mode_tabs.addTab(self._create_placeholder_mode("Run Mode", "Execution control (Start / Pause / Step), current block & recovery."), "Run")
        self.mode_tabs.addTab(self._create_placeholder_mode("Monitor Mode", "Live joint plots, target vs measured tracking, lost-step analysis."), "Monitor")

    def _create_placeholder_mode(self, title: str, description: str) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setAlignment(Qt.AlignCenter)
        lbl_title = QLabel(title)
        lbl_title.setStyleSheet("font-size: 20px; font-weight: 800; color: #63b3ed;")
        lbl_desc = QLabel(description)
        lbl_desc.setStyleSheet("color: #94a3b8; font-size: 14px;")
        layout.addWidget(lbl_title)
        layout.addWidget(lbl_desc)
        return widget

    def _create_manual_mode_widget(self) -> QWidget:
        """Creates interactive manual jog controls to test motion right away."""
        page = QWidget()
        layout = QHBoxLayout(page)

        # Arm A Manual Jog Group
        group_a = QGroupBox("Arm A - Live Joint Jog")
        layout_a = QVBoxLayout(group_a)
        self.arm_a_pos_labels = []

        for i in range(1, 7):
            row = QHBoxLayout()
            row.addWidget(QLabel(f"Joint {i}:"))
            btn_minus = QPushButton("-")
            btn_minus.setFixedWidth(36)
            btn_minus.clicked.connect(lambda _, j=i: self._on_jog_clicked("arm_a", j, -10.0))
            btn_plus = QPushButton("+")
            btn_plus.setFixedWidth(36)
            btn_plus.clicked.connect(lambda _, j=i: self._on_jog_clicked("arm_a", j, 10.0))
            val_lbl = QLabel("0.0°")
            val_lbl.setFixedWidth(60)
            val_lbl.setStyleSheet("font-weight: 700; color: #63b3ed;")
            self.arm_a_pos_labels.append(val_lbl)

            row.addWidget(btn_minus)
            row.addWidget(btn_plus)
            row.addWidget(val_lbl)
            layout_a.addLayout(row)

        btn_home_a = QPushButton("Move to Zero / Home")
        btn_home_a.clicked.connect(lambda: self._on_move_zero("arm_a"))
        layout_a.addWidget(btn_home_a)
        layout.addWidget(group_a)

        # Arm B Manual Jog Group
        group_b = QGroupBox("Arm B - Live Joint Jog")
        layout_b = QVBoxLayout(group_b)
        self.arm_b_pos_labels = []

        for i in range(1, 7):
            row = QHBoxLayout()
            row.addWidget(QLabel(f"Joint {i}:"))
            btn_minus = QPushButton("-")
            btn_minus.setFixedWidth(36)
            btn_minus.clicked.connect(lambda _, j=i: self._on_jog_clicked("arm_b", j, -10.0))
            btn_plus = QPushButton("+")
            btn_plus.setFixedWidth(36)
            btn_plus.clicked.connect(lambda _, j=i: self._on_jog_clicked("arm_b", j, 10.0))
            val_lbl = QLabel("0.0°")
            val_lbl.setFixedWidth(60)
            val_lbl.setStyleSheet("font-weight: 700; color: #68d391;")
            self.arm_b_pos_labels.append(val_lbl)

            row.addWidget(btn_minus)
            row.addWidget(btn_plus)
            row.addWidget(val_lbl)
            layout_b.addLayout(row)

        btn_home_b = QPushButton("Move to Zero / Home")
        btn_home_b.clicked.connect(lambda: self._on_move_zero("arm_b"))
        layout_b.addWidget(btn_home_b)
        layout.addWidget(group_b)

        return page

    def _build_status_bar(self) -> None:
        status_bar = QStatusBar(self)
        self.setStatusBar(status_bar)
        self.status_msg = QLabel("Ready")
        status_bar.addWidget(self.status_msg, 1)

    # --------------------------------------------------------------------------
    # Signal Handlers & Motion Dispatch through Gate
    # --------------------------------------------------------------------------

    def _connect_signals(self) -> None:
        self.estop_btn.clicked.connect(self._on_estop_toggled)
        self.signals.safety_changed.connect(self._on_safety_changed)
        self.signals.telemetry_received.connect(self._on_telemetry_received)

    @Slot(bool)
    def _on_estop_toggled(self, checked: bool) -> None:
        if checked:
            self.estop_btn.setText("E-STOP ENGAGED (CLICK TO CLEAR)")
            self.gate.trigger_estop("Operator button on UI toolbar")
            self._log_message("[SAFETY] Emergency Stop activated by operator.")
        else:
            self.estop_btn.setText("EMERGENCY STOP")
            self.gate.clear_estop()
            self._log_message("[SAFETY] Emergency Stop released by operator.")

    @Slot(str, bool, float)
    def _on_safety_changed(self, state: str, estop: bool, min_dist: float) -> None:
        # Update badge
        self.safety_badge.setText(state)
        if state == "SAFE":
            self.safety_badge.setObjectName("safetyBadgeSafe")
        elif state == "SLOW":
            self.safety_badge.setObjectName("safetyBadgeSlow")
        else:
            self.safety_badge.setObjectName("safetyBadgeStop")

        # Force style re-polish
        self.safety_badge.style().unpolish(self.safety_badge)
        self.safety_badge.style().polish(self.safety_badge)

        self.min_dist_label.setText(f"Min Distance: {min_dist:.1f} mm")

        # Update E-Stop button state if triggered externally
        if estop != self.estop_btn.isChecked():
            self.estop_btn.setChecked(estop)
            self.estop_btn.setText(
                "E-STOP ENGAGED (CLICK TO CLEAR)" if estop else "EMERGENCY STOP"
            )

    @Slot(str, object)
    def _on_telemetry_received(self, arm_name: str, response: ResponseType) -> None:
        if isinstance(response, PositionResponse):
            labels = self.arm_a_pos_labels if arm_name == "arm_a" else self.arm_b_pos_labels
            angles = response.stepper_angles_deg
            for i in range(min(len(labels), len(angles))):
                labels[i].setText(f"{angles[i]:.1f}°")

        elif isinstance(response, StatusResponse):
            # Log significant status changes
            if response.state == ArmState.FAULT:
                self._log_message(f"[{arm_name.upper()}] FAULT: {response.message} (code {response.fault_code.value})")

    def _on_jog_clicked(self, arm_name: str, joint_id: int, step_deg: float) -> None:
        """Jog a joint by submitting a relative increment through the gate."""
        link = self.arm_links.get(arm_name)
        if not link:
            return

        # Fetch current angles
        current_angles = getattr(link, "current_angles", [0.0] * 6)
        target = list(current_angles)
        idx = joint_id - 1
        if 0 <= idx < len(target):
            target[idx] += step_deg

        cmd = MoveJointsCommand(joint_angles_deg=target, speed_deg_s=35.0)
        accepted, reason = self.gate.submit_command(arm_name, cmd)

        if accepted:
            self._log_message(f"[{arm_name.upper()}] Commanded J{joint_id} to {target[idx]:.1f}°")
        else:
            self._log_message(f"[{arm_name.upper()}] Command blocked: {reason}")

    def _on_move_zero(self, arm_name: str) -> None:
        cmd = MoveJointsCommand(joint_angles_deg=[0.0] * 6, speed_deg_s=25.0)
        accepted, reason = self.gate.submit_command(arm_name, cmd)
        if accepted:
            self._log_message(f"[{arm_name.upper()}] Moving all joints to 0.0°")
        else:
            self._log_message(f"[{arm_name.upper()}] Command blocked: {reason}")

    def _log_message(self, text: str) -> None:
        self.terminal_view.appendPlainText(text)
