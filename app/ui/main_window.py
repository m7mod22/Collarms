"""Main application shell window for Dual Robotic Arm Control System.

Architectural Rules:
- UI thread stays responsive: zero slow I/O, serial reads, or blocking loops.
- Receives telemetry and safety updates exclusively via Qt Signals.
- Communicates user intent back to core via CommandGate (never touching serial directly).
- Hosts persistent Emergency Stop, connection status indicators, and mode pages.
"""

from __future__ import annotations

import logging
import os
from datetime import datetime
from pathlib import Path
from typing import Dict, Optional

from PySide6.QtCore import QObject, QTimer, Qt, Signal, Slot
from PySide6.QtGui import QIcon, QPixmap
from PySide6.QtWidgets import (
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMenu,
    QMessageBox,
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

from app.core.arm_link import BaseArmLink, FakeArmLink, SerialArmLink
from app.core.gate import CommandGate, SafetyState
from app.core.kinematics import default_ready_angles
from app.core.storage import get_storage
from app.core.protocol import (
    ArmState,
    DeltaControllerResponse,
    JogCommand,
    MoveJointsCommand,
    PositionResponse,
    ResponseType,
    StatusResponse,
    StopCommand,
)
from app.core.ros_client import RosClientBridge
from app.core.telemetry import SystemHealthStatus, evaluate_system_health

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
        auto_start_ros2: Optional[bool] = None,
        ros_bridge: Optional[RosClientBridge] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links

        self._closing = False
        self.signals = BridgeSignals(self)
        self._load_configured_joint_limits()
        self._init_backend_hooks()

        self.setWindowTitle("Collarms")
        self.resize(1280, 800)
        self.setMinimumSize(1150, 720)

        # Set Window Icon
        logo_path = Path(__file__).parent / "resources" / "Collarms_logo.jpeg"
        if not logo_path.exists():
            logo_path = Path(__file__).parent / "resources" / "icon.png"
        if logo_path.exists():
            self.setWindowIcon(QIcon(str(logo_path)))

        from PySide6.QtWidgets import QApplication
        from app.ui.theme import apply_dark_palette
        apply_dark_palette(QApplication.instance())
        apply_dark_palette(self)

        self.arm_a_pos_labels: list = []
        self.arm_b_pos_labels: list = []

        self._build_ui()
        self._connect_signals()

        if auto_start_ros2 is None:
            auto_start_ros2 = os.environ.get("QT_QPA_PLATFORM") != "offscreen"

        self.ros_bridge = ros_bridge or RosClientBridge(
            gate=self.gate,
            enable_ros=bool(auto_start_ros2),
        )
        self.ros_bridge.start()

        if auto_start_ros2 and hasattr(self, "twin_view"):
            QTimer.singleShot(0, self.twin_view._start_workspace)

    # --------------------------------------------------------------------------
    # Backend Bridge Wiring
    # --------------------------------------------------------------------------

    def _load_configured_joint_limits(self) -> None:
        """Apply joint limits from arms.yaml onto CommandGate when present."""
        try:
            cfg = get_storage().load_config()
            arms_cfg = cfg.get("arms", {}) if isinstance(cfg, dict) else {}
            for arm_key in ("arm_a", "arm_b"):
                joints_cfg = arms_cfg.get(arm_key, {}).get("joints") if isinstance(arms_cfg.get(arm_key), dict) else None
                if isinstance(joints_cfg, list) and len(joints_cfg) >= 6:
                    limits = [
                        (float(j.get("min_deg", -200.0)), float(j.get("max_deg", 200.0)))
                        for j in joints_cfg[:6]
                    ]
                    self.gate.set_joint_limits(arm_key, limits)
        except Exception as exc:
            logger.debug(f"Could not load configured joint limits: {exc}")

    def _init_backend_hooks(self) -> None:
        """Connect gate and arm link callbacks to Qt signals."""
        def on_gate_change(state: SafetyState, estop: bool, min_dist: float) -> None:
            if not getattr(self, "_closing", False):
                try:
                    self.signals.safety_changed.emit(state.value, estop, min_dist)
                except RuntimeError:
                    pass

        self._gate_listener = on_gate_change
        self.gate.add_listener(on_gate_change)

        self._link_listeners = []
        self._attach_arm_link_listeners()

    def _attach_arm_link_listeners(self) -> None:
        """Attach Qt signal bridge listeners to the current self.arm_links."""
        for link, handler in getattr(self, "_link_listeners", []):
            try:
                link.remove_listener(handler)
            except Exception:
                pass
        self._link_listeners = []
        for arm_name, link in self.arm_links.items():
            def make_handler(name: str):
                def handler(resp):
                    if not getattr(self, "_closing", False):
                        try:
                            self.signals.telemetry_received.emit(name, resp)
                        except RuntimeError:
                            pass
                return handler
            h = make_handler(arm_name)
            self._link_listeners.append((link, h))
            link.add_listener(h)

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

        # Terminal layout preference (default: "four")
        self.terminal_preference = "four"

        # 2. Main Vertical Splitter: Top is Middle Workcell (Twin + Modes), Bottom is Terminals
        self.main_vertical_splitter = QSplitter(Qt.Vertical)
        main_layout.addWidget(self.main_vertical_splitter)

        # 3. Middle Horizontal Splitter: Left is ROS2 3D Twin, Right is Mode Tabs
        self.middle_splitter = QSplitter(Qt.Horizontal)

        from app.ui.widgets.twin_view import TwinViewWidget
        self.twin_view = TwinViewWidget(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.twin_view.camera_fullscreen_changed.connect(self.set_camera_fullscreen)
        self._camera_fullscreen_active: bool = False
        self._camera_fs_saved_state: Optional[dict] = None
        self.middle_splitter.addWidget(self.twin_view)

        self.mode_tabs = QTabWidget()
        self._build_mode_tabs()
        if hasattr(self, "show_hide_mode"):
            self.twin_view.workspace_state_changed.connect(self.show_hide_mode._sync_rviz_button)
        self.middle_splitter.addWidget(self.mode_tabs)
        self.middle_splitter.setStretchFactor(0, 1)
        self.middle_splitter.setStretchFactor(1, 1)

        self.main_vertical_splitter.addWidget(self.middle_splitter)

        # 4. Bottom Quad-Terminals Lower Panel (Section 4 of spec)
        from app.ui.widgets.terminal_panel import QuadTerminalPanel
        self.terminal_panel = QuadTerminalPanel(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.terminal_panel.set_layout_mode(self.terminal_preference)
        self._sync_terminal_port_selectors()
        self.terminal_panel.port_selector_a.currentTextChanged.connect(
            lambda txt: self._on_terminal_port_changed("arm_a", txt)
        )
        self.terminal_panel.port_selector_b.currentTextChanged.connect(
            lambda txt: self._on_terminal_port_changed("arm_b", txt)
        )
        self.terminal_view = self.terminal_panel.term_top_a.editor  # fallback reference for logs
        self.main_vertical_splitter.addWidget(self.terminal_panel)
        self.main_vertical_splitter.setStretchFactor(0, 4)
        self.main_vertical_splitter.setStretchFactor(1, 2)

        # Tab switch hook to auto-hide terminals in Teach Mode (spec 3.1)
        self.mode_tabs.currentChanged.connect(self._on_tab_changed)

        # 5. Status Bar
        self._build_status_bar()

    def _build_toolbar(self) -> None:
        toolbar = QToolBar("Safety and Connection Toolbar", self)
        toolbar.setMovable(False)
        toolbar.setStyleSheet("QToolBar { spacing: 8px; padding: 4px 8px; }")
        self.addToolBar(toolbar)

        # 1. Program Name & Logo
        logo_path = Path(__file__).parent / "resources" / "Collarms_logo.jpeg"
        if not logo_path.exists():
            logo_path = Path(__file__).parent / "resources" / "icon.png"
        if logo_path.exists():
            logo_lbl = QLabel()
            pix = QPixmap(str(logo_path)).scaled(26, 26, Qt.KeepAspectRatio, Qt.SmoothTransformation)
            logo_lbl.setPixmap(pix)
            logo_lbl.setStyleSheet("margin-left: 4px; margin-right: 2px;")
            toolbar.addWidget(logo_lbl)

        title_label = QLabel("COLLARMS")
        title_label.setStyleSheet("font-size: 15px; font-weight: 900; color: #63b3ed; letter-spacing: 1.5px; margin-right: 8px; margin-left: 2px;")
        toolbar.addWidget(title_label)

        # 2. Emergency Stop Button
        self.estop_btn = QPushButton("EMERGENCY STOP")
        self.estop_btn.setObjectName("estopButton")
        self.estop_btn.setCheckable(True)
        toolbar.addWidget(self.estop_btn)

        toolbar.addSeparator()

        # 3. Dedicated Direct Homing Action Buttons
        self.btn_home_all = QPushButton("🏠 Home All")
        self.btn_home_all.setObjectName("homeButton")
        self.btn_home_all.setToolTip("Sequentially home both Arm A and Arm B to folded home posture")
        self.btn_home_all.clicked.connect(self._on_home_all_clicked)
        toolbar.addWidget(self.btn_home_all)

        self.btn_home_a = QPushButton("Home A")
        self.btn_home_a.setToolTip("Home Arm A to 0°")
        self.btn_home_a.setStyleSheet("padding: 4px 8px; font-weight: 700; font-size: 11px; background-color: #2b6cb0; border-radius: 4px;")
        self.btn_home_a.clicked.connect(lambda: self._on_home_arm_clicked("arm_a"))
        toolbar.addWidget(self.btn_home_a)

        self.btn_home_b = QPushButton("Home B")
        self.btn_home_b.setToolTip("Home Arm B to 0°")
        self.btn_home_b.setStyleSheet("padding: 4px 8px; font-weight: 700; font-size: 11px; background-color: #c05621; border-radius: 4px;")
        self.btn_home_b.clicked.connect(lambda: self._on_home_arm_clicked("arm_b"))
        toolbar.addWidget(self.btn_home_b)

        self.home_btn = self.btn_home_all  # compatibility alias

        toolbar.addSeparator()

        # 4. Arm State Indicators (IDLE, MOVING, RUNNING)
        lbl_arm_states = QLabel("Arm States:")
        lbl_arm_states.setStyleSheet("color: #a0aec0; font-weight: 600; margin-left: 4px; margin-right: 2px;")
        toolbar.addWidget(lbl_arm_states)

        self.arm_a_state_badge = QLabel("Arm A: IDLE")
        self.arm_a_state_badge.setAlignment(Qt.AlignCenter)
        self.arm_a_state_badge.setMinimumWidth(95)
        self.arm_a_state_badge.setStyleSheet("background-color: #4a5568; color: #e2e8f0; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;")
        toolbar.addWidget(self.arm_a_state_badge)

        self.arm_b_state_badge = QLabel("Arm B: IDLE")
        self.arm_b_state_badge.setAlignment(Qt.AlignCenter)
        self.arm_b_state_badge.setMinimumWidth(95)
        self.arm_b_state_badge.setStyleSheet("background-color: #4a5568; color: #e2e8f0; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;")
        toolbar.addWidget(self.arm_b_state_badge)

        toolbar.addSeparator()

        # 5. Independent Health Notifiers (Arm A & Arm B)
        lbl_health_a = QLabel("Arm A Health:")
        lbl_health_a.setStyleSheet("color: #a0aec0; font-weight: 600; margin-left: 6px; margin-right: 2px;")
        toolbar.addWidget(lbl_health_a)

        self.arm_a_health_badge = QLabel("Perfect")
        self.arm_a_health_badge.setAlignment(Qt.AlignCenter)
        self.arm_a_health_badge.setMinimumWidth(80)
        self.arm_a_health_badge.setStyleSheet("background-color: #1c4532; color: #48bb78; border: 1px solid #2f855a; border-radius: 6px; padding: 4px 8px; font-weight: 700; font-size: 11px;")
        toolbar.addWidget(self.arm_a_health_badge)

        lbl_health_b = QLabel("Arm B Health:")
        lbl_health_b.setStyleSheet("color: #a0aec0; font-weight: 600; margin-left: 6px; margin-right: 2px;")
        toolbar.addWidget(lbl_health_b)

        self.arm_b_health_badge = QLabel("Perfect")
        self.arm_b_health_badge.setAlignment(Qt.AlignCenter)
        self.arm_b_health_badge.setMinimumWidth(80)
        self.arm_b_health_badge.setStyleSheet("background-color: #1c4532; color: #48bb78; border: 1px solid #2f855a; border-radius: 6px; padding: 4px 8px; font-weight: 700; font-size: 11px;")
        toolbar.addWidget(self.arm_b_health_badge)

        self.maintenance_badge = self.arm_a_health_badge  # compatibility alias

        toolbar.addSeparator()

        # 6. Collision State Notifier (Far, Close, Almost collided)
        lbl_collision = QLabel("Collision:")
        lbl_collision.setStyleSheet("color: #a0aec0; font-weight: 600; margin-left: 6px; margin-right: 2px;")
        toolbar.addWidget(lbl_collision)

        self.collision_badge = QLabel("Far")
        self.collision_badge.setAlignment(Qt.AlignCenter)
        self.collision_badge.setMinimumWidth(80)
        self.collision_badge.setStyleSheet("background-color: #22543d; color: #68d391; border: 1px solid #38a169; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;")
        toolbar.addWidget(self.collision_badge)

        toolbar.addSeparator()

        # 6b. Hardware / Simulation Mode Indicator
        self.hardware_mode_badge = QLabel("SIM")
        self.hardware_mode_badge.setAlignment(Qt.AlignCenter)
        self.hardware_mode_badge.setMinimumWidth(92)
        toolbar.addWidget(self.hardware_mode_badge)
        self._update_hardware_mode_badge()

        toolbar.addSeparator()

        # 7. Live System Date & Time Clock
        self.lbl_live_clock = QLabel(datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
        self.lbl_live_clock.setAlignment(Qt.AlignCenter)
        self.lbl_live_clock.setToolTip("Current live system date and time")
        self.lbl_live_clock.setStyleSheet(
            "font-family: monospace; background-color: #151822; color: #90cdf4; "
            "border: 1px solid #2d3748; border-radius: 6px; padding: 4px 10px; "
            "font-weight: 700; font-size: 11px; margin-left: 4px;"
        )
        toolbar.addWidget(self.lbl_live_clock)

        self._clock_timer = QTimer(self)
        self._clock_timer.setInterval(1000)
        self._clock_timer.timeout.connect(self._update_live_clock)
        self._clock_timer.start()

    def _update_live_clock(self) -> None:
        txt = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        if self.lbl_live_clock.text() != txt:
            self.lbl_live_clock.setText(txt)

    def _build_mode_tabs(self) -> None:
        """Create tab views for each of the 6 application modes."""
        from app.ui.modes.monitor_mode import MonitorMode
        from app.ui.modes.manual_mode import ManualJogMode
        from app.ui.modes.teach_mode import TeachMode
        from app.ui.modes.run_mode import RunProgramMode
        from app.ui.modes.analytics_mode import AnalyticsMode
        from app.ui.modes.show_hide_mode import ShowHideMode

        self.monitor_mode = MonitorMode(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.mode_tabs.addTab(self.monitor_mode, "Monitor")
        self.manual_jog_mode = ManualJogMode(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.manual_mode = self.manual_jog_mode  # backwards compatibility alias
        self.mode_tabs.addTab(self.manual_jog_mode, "Manual jog")
        self.teach_mode = TeachMode(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.mode_tabs.addTab(self.teach_mode, "Teach")
        self.run_program_mode = RunProgramMode(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.mode_tabs.addTab(self.run_program_mode, "Run program")
        self.analytics_mode = AnalyticsMode(
            gate=self.gate,
            arm_links=self.arm_links,
            telemetry_manager=self.monitor_mode.manager,
            parent=self,
        )
        self.mode_tabs.addTab(self.analytics_mode, "Analytics and diagnosis")
        self.analytics_mode.diagnosis_compiled.connect(self._on_diagnosis_compiled)
        if self.analytics_mode.latest_report is not None:
            self._on_diagnosis_compiled(self.analytics_mode.latest_report)
        self.show_hide_mode = ShowHideMode(main_window=self, parent=self)
        self.mode_tabs.addTab(self.show_hide_mode, "Options")

        self.mode_tabs.currentChanged.connect(self._on_mode_tab_changed)

    def _on_mode_tab_changed(self, index: int) -> None:
        current_widget = self.mode_tabs.widget(index)
        if hasattr(current_widget, "_refresh_live_data"):
            current_widget._refresh_live_data()
        elif hasattr(current_widget, "_refresh_summary"):
            current_widget._refresh_summary()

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

    @Slot(bool)
    def _on_predictive_guard_toggled(self, checked: bool) -> None:
        self.gate.set_predictive_guard(checked)
        self._log_message(f"[GATE] Predictive Collision Guard {'ENABLED' if checked else 'DISABLED'}.")

    @Slot(bool)
    def _on_expert_mode_toggled(self, checked: bool) -> None:
        self.gate.set_expert_mode(checked)
        self._log_message(f"[GATE] Expert Mode {'ENABLED' if checked else 'DISABLED'}.")

    @Slot(str, bool)
    def _on_expert_capability_toggled(self, capability: str, checked: bool) -> None:
        self.gate.set_expert_capability(capability, checked)
        self._log_message(f"[GATE] Expert capability '{capability}' {'ENABLED' if checked else 'DISABLED'}.")

    @Slot(str, bool, float)
    def _on_safety_changed(self, state: str, estop: bool, min_dist: float) -> None:
        old_state = getattr(self, "_last_safety_state", None)
        norm_state = str(state).upper().strip()

        if hasattr(self, "collision_badge") and self.collision_badge is not None:
            if estop or norm_state == "STOP":
                target_text = "Collided!"
                style = "background-color: #742a2a; color: #f56565; border: 1px solid #e53e3e; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            elif norm_state == "DANGER":
                target_text = "Danger"
                style = "background-color: #9c4221; color: #f6ad55; border: 1px solid #dd6b20; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            elif norm_state in ("CLOSE", "SLOW"):
                target_text = "Close"
                style = "background-color: #744210; color: #ecc94b; border: 1px solid #d69e2e; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            else:
                target_text = "Far"
                style = "background-color: #22543d; color: #68d391; border: 1px solid #38a169; border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"

            if self.collision_badge.text() != target_text:
                self.collision_badge.setText(target_text)
                self.collision_badge.setStyleSheet(style)
            self.collision_badge.setToolTip(f"Safety: {norm_state} | Min inter-arm distance: {min_dist:.1f} mm")

        if norm_state != old_state:
            self._last_safety_state = norm_state
            if norm_state == "STOP":
                self._log_message(f"[COLLISION] Inter-arm collision detected! (Min distance: {min_dist:.1f} mm) — Motion halted.")
            elif norm_state == "DANGER":
                self._log_message(f"[COLLISION] Arms in danger zone (Min distance: {min_dist:.1f} mm) — Speed scaled to 80%.")
            elif norm_state in ("CLOSE", "SLOW"):
                self._log_message(f"[COLLISION] Arms close (Min distance: {min_dist:.1f} mm) — Speed scaled to 60%.")

        # Update E-Stop button state against authoritative gate state (prevents stale queued signals re-checking a cleared E-Stop)
        actual_estop = self.gate.is_estop_active
        if actual_estop != self.estop_btn.isChecked():
            self.estop_btn.setChecked(actual_estop)
            self.estop_btn.setText(
                "E-STOP ENGAGED (CLICK TO CLEAR)" if actual_estop else "EMERGENCY STOP"
            )

    @Slot(object)
    def _on_diagnosis_compiled(self, report: object) -> None:
        """Sync top toolbar Arm A/B health badges and Monitor motor cards from compiled diagnosis."""
        if report is None:
            return
        for arm_name, status in (
            ("arm_a", getattr(report, "arm_a_status", SystemHealthStatus.OPTIMAL)),
            ("arm_b", getattr(report, "arm_b_status", SystemHealthStatus.OPTIMAL)),
        ):
            badge = getattr(self, "arm_a_health_badge", None) if arm_name == "arm_a" else getattr(self, "arm_b_health_badge", None)
            if badge is None:
                continue
            target_text = (
                "Perfect"
                if status == SystemHealthStatus.OPTIMAL
                else "Good"
                if status == SystemHealthStatus.OPERATIONAL
                else "Poor"
                if status == SystemHealthStatus.WARNING
                else "Faulty"
            )
            if badge.text() != target_text:
                badge.setText(target_text)
                if status == SystemHealthStatus.OPTIMAL:
                    badge.setStyleSheet("background-color: #1c4532; color: #48bb78; border: 1px solid #2f855a; border-radius: 6px; padding: 4px 8px; font-weight: 700; font-size: 11px;")
                elif status == SystemHealthStatus.OPERATIONAL:
                    badge.setStyleSheet("background-color: #22543d; color: #68d391; border: 1px solid #38a169; border-radius: 6px; padding: 4px 8px; font-weight: 700; font-size: 11px;")
                elif status == SystemHealthStatus.WARNING:
                    badge.setStyleSheet("background-color: #744210; color: #ecc94b; border: 1px solid #d69e2e; border-radius: 6px; padding: 4px 8px; font-weight: 700; font-size: 11px;")
                else:
                    badge.setStyleSheet("background-color: #742a2a; color: #f56565; border: 1px solid #e53e3e; border-radius: 6px; padding: 4px 8px; font-weight: 700; font-size: 11px;")

        if hasattr(self, "monitor_mode") and hasattr(self.monitor_mode, "apply_compiled_health"):
            self.monitor_mode.apply_compiled_health(report)

    @Slot(str, object)
    def _on_telemetry_received(self, arm_name: str, response: ResponseType) -> None:
        # 1. Forward to TwinViewWidget
        if hasattr(self, "twin_view"):
            self.twin_view.on_telemetry(arm_name, response)

        # 2. Forward to MonitorMode (telemetry recording & live numbers/graphs)
        if hasattr(self, "monitor_mode") and hasattr(self.monitor_mode, "on_telemetry"):
            self.monitor_mode.on_telemetry(arm_name, response)

        if isinstance(response, PositionResponse):
            link = self.arm_links.get(arm_name)
            if link and hasattr(link, "state"):
                self._update_arm_state_badge(arm_name, link.state)

            angles = response.encoder_angles_deg or response.stepper_angles_deg
            if angles:
                if hasattr(self, "ros_bridge") and self.ros_bridge is not None and all(v is not None for v in angles[:6]):
                    self.ros_bridge.update_joint_positions(arm_name, angles)

                manual_widget = getattr(self, "manual_jog_mode", getattr(self, "manual_mode", None))
                if manual_widget and hasattr(manual_widget, "on_telemetry"):
                    manual_widget.on_telemetry(arm_name, angles)
                if hasattr(self, "teach_mode") and hasattr(self.teach_mode, "on_telemetry"):
                    self.teach_mode.on_telemetry(arm_name, angles)

                labels = getattr(self, "arm_a_pos_labels", []) if arm_name == "arm_a" else getattr(self, "arm_b_pos_labels", [])
                if labels:
                    for i in range(min(len(labels), len(angles))):
                        if angles[i] is None:
                            continue
                        txt = f"{angles[i]:.1f}°"
                        if labels[i].text() != txt:
                            labels[i].setText(txt)

        elif isinstance(response, DeltaControllerResponse):
            manual_widget = getattr(self, "manual_jog_mode", getattr(self, "manual_mode", None))
            if manual_widget and hasattr(manual_widget, "on_controller_telemetry"):
                manual_widget.on_controller_telemetry(arm_name, response)

        elif isinstance(response, StatusResponse):
            self._update_arm_state_badge(arm_name, response.state)
            # Log significant status changes
            if response.state == ArmState.FAULT:
                self._log_message(f"[{arm_name.upper()}] FAULT: {response.message} (code {response.fault_code.value})")

    def _update_arm_state_badge(self, arm_name: str, state: str | ArmState) -> None:
        """Updates the physical state indicator badge for Arm A or Arm B.

        Supports the 4 physical states: IDLE, MANUAL, RUNNING, FAULT (plus HOMING).
        """
        badge = getattr(self, "arm_a_state_badge", None) if arm_name == "arm_a" else getattr(self, "arm_b_state_badge", None)
        if badge is None:
            return

        # Normalize state
        raw_val = state.value if isinstance(state, ArmState) else str(state)
        normalized = raw_val.strip().upper()

        if normalized in ("JOGGING", "MANUAL", "JOG"):
            display_state = "MANUAL"
            bg, fg, bd = "#2b6cb0", "#bee3f8", "#3182ce"
        elif normalized in ("RUNNING", "MOVING"):
            is_prog_running = hasattr(self, "run_program_mode") and hasattr(self.run_program_mode, "runner") and getattr(self.run_program_mode.runner, "is_running", False)
            if normalized == "RUNNING" or is_prog_running:
                display_state = "RUNNING"
                bg, fg, bd = "#22543d", "#68d391", "#38a169"
            else:
                display_state = "MANUAL"
                bg, fg, bd = "#2b6cb0", "#bee3f8", "#3182ce"
        elif normalized == "HOMING":
            display_state = "HOMING"
            bg, fg, bd = "#2c5282", "#90cdf4", "#4299e1"
        elif normalized in ("FAULT", "ERROR", "STOPPED"):
            if normalized == "STOPPED":
                display_state = "IDLE"
                bg, fg, bd = "#4a5568", "#e2e8f0", "#718096"
            else:
                display_state = "FAULT"
                bg, fg, bd = "#742a2a", "#f56565", "#e53e3e"
        else:  # IDLE or default
            display_state = "IDLE"
            bg, fg, bd = "#4a5568", "#e2e8f0", "#718096"

        arm_label = "Arm A" if arm_name == "arm_a" else "Arm B"
        target_text = f"{arm_label}: {display_state}"
        if badge.text() != target_text:
            badge.setText(target_text)
            badge.setStyleSheet(
                f"background-color: {bg}; color: {fg}; border: 1px solid {bd}; "
                f"border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            )


    def _get_arm_jog_speed(self, arm_name: str) -> float:
        """Fetch the current operator-selected jog speed from the Manual Jog panel."""
        try:
            manual_widget = getattr(self, "manual_jog_mode", getattr(self, "manual_mode", None))
            if manual_widget and hasattr(manual_widget, "jog_panel"):
                arm_widget = getattr(manual_widget.jog_panel, f"{arm_name}_widget", None)
                if arm_widget and hasattr(arm_widget, "spin_speed"):
                    return float(arm_widget.spin_speed.value())
        except Exception:
            pass
        return 25.0

    def _on_home_arm_clicked(self, arm_name: str) -> None:
        """Dispatches homing command to arm at the operator-selected jog speed."""
        self._update_arm_state_badge(arm_name, "HOMING")
        speed = self._get_arm_jog_speed(arm_name)
        accepted, _ = self.gate.home_arm(arm_name, speed_pct=speed)
        link = self.arm_links.get(arm_name)
        if not accepted or (link and not link.is_connected):
            home_q = default_ready_angles(arm_name)
            manual_widget = getattr(self, "manual_jog_mode", getattr(self, "manual_mode", None))
            if manual_widget and hasattr(manual_widget, "on_telemetry"):
                manual_widget.on_telemetry(arm_name, list(home_q))
            if hasattr(self, "teach_mode") and hasattr(self.teach_mode, "on_telemetry"):
                self.teach_mode.on_telemetry(arm_name, list(home_q))

    def _on_home_all_clicked(self) -> None:
        """Sequentially homes both arms at their operator-selected jog speeds."""
        self._update_arm_state_badge("arm_a", "HOMING")
        self._update_arm_state_badge("arm_b", "HOMING")
        speed_a = self._get_arm_jog_speed("arm_a")
        speed_b = self._get_arm_jog_speed("arm_b")
        accepted, _ = self.gate.home_all(speed_pct_first=speed_a, speed_pct_second=speed_b)
        link_a = self.arm_links.get("arm_a")
        link_b = self.arm_links.get("arm_b")
        if not accepted or (link_a and not link_a.is_connected) or (link_b and not link_b.is_connected):
            home_a = default_ready_angles("arm_a")
            home_b = default_ready_angles("arm_b")
            manual_widget = getattr(self, "manual_jog_mode", getattr(self, "manual_mode", None))
            if manual_widget and hasattr(manual_widget, "on_telemetry"):
                manual_widget.on_telemetry("arm_a", list(home_a))
                manual_widget.on_telemetry("arm_b", list(home_b))
            if hasattr(self, "teach_mode") and hasattr(self.teach_mode, "on_telemetry"):
                self.teach_mode.on_telemetry("arm_a", list(home_a))
                self.teach_mode.on_telemetry("arm_b", list(home_b))

    def is_real_hardware_mode(self) -> bool:
        """Return True when active links use physical SerialArmLink instead of FakeArmLink."""
        return any(not isinstance(link, FakeArmLink) for link in self.arm_links.values())

    def _update_hardware_mode_badge(self) -> None:
        """Update toolbar hardware/simulation badge from live arm_links state."""
        badge = getattr(self, "hardware_mode_badge", None)
        if badge is None:
            return
        if not self.is_real_hardware_mode():
            badge.setText("SIM MODE")
            badge.setToolTip("Software simulation active (FakeArmLink; no hardware needed)")
            badge.setStyleSheet(
                "background-color: #2c5282; color: #bee3f8; border: 1px solid #3182ce; "
                "border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            )
            return

        conn_a = bool(self.arm_links.get("arm_a") and self.arm_links["arm_a"].is_connected)
        conn_b = bool(self.arm_links.get("arm_b") and self.arm_links["arm_b"].is_connected)
        if conn_a and conn_b:
            badge.setText("REAL: READY")
            badge.setToolTip("Real Arduino Mega hardware connected (Protocol 2.1 verified)")
            badge.setStyleSheet(
                "background-color: #1c4532; color: #48bb78; border: 1px solid #2f855a; "
                "border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            )
        else:
            badge.setText("REAL: NO HW")
            badge.setToolTip("Real Operation selected but Arduino Mega hardware is disconnected")
            badge.setStyleSheet(
                "background-color: #742a2a; color: #feb2b2; border: 1px solid #e53e3e; "
                "border-radius: 6px; padding: 4px 10px; font-weight: 700; font-size: 11px;"
            )

    def _resolve_serial_port_and_baud(self, arm_name: str, cfg: dict) -> tuple[str, int]:
        serial_cfg = cfg.get("serial", {}) if isinstance(cfg, dict) else {}
        arm_serial = serial_cfg.get(arm_name, {}) if isinstance(serial_cfg.get(arm_name), dict) else {}
        default_port = "/dev/ttyACM0" if arm_name == "arm_a" else "/dev/ttyACM1"
        port = str(arm_serial.get("port", default_port))
        baud = int(arm_serial.get("baudrate", 250000))
        return port, baud

    def _sync_terminal_port_selectors(self) -> None:
        """Keep QuadTerminalPanel port dropdowns synchronized with saved serial ports or Sim mode."""
        panel = getattr(self, "terminal_panel", None)
        if panel is None:
            return
        ports = get_storage().load_serial_ports()
        use_real = self.is_real_hardware_mode()
        for selector, arm_key, fake_label in (
            (panel.port_selector_a, "arm_a", "FakeArmLink (A)"),
            (panel.port_selector_b, "arm_b", "FakeArmLink (B)"),
        ):
            selector.blockSignals(True)
            target = ports[arm_key] if use_real else fake_label
            if selector.findText(target) < 0:
                selector.insertItem(0, target)
            idx = selector.findText(target)
            if idx >= 0:
                selector.setCurrentIndex(idx)
            selector.blockSignals(False)

    def _on_terminal_port_changed(self, arm_name: str, text: str) -> None:
        cleaned = str(text or "").strip()
        if not cleaned or cleaned.startswith("FakeArmLink"):
            return
        if arm_name == "arm_a":
            get_storage().save_serial_ports(arm_a_port=cleaned)
        else:
            get_storage().save_serial_ports(arm_b_port=cleaned)
        opts = getattr(self, "show_hide_mode", None)
        if opts is not None and hasattr(opts, "sync_port_combos_from_storage"):
            opts.sync_port_combos_from_storage()

    def set_serial_ports(self, port_a: str, port_b: str) -> tuple[bool, str]:
        """Persist Arm A & Arm B serial ports and reconnect if currently in Real Operation mode."""
        get_storage().save_serial_ports(arm_a_port=port_a, arm_b_port=port_b)
        self._sync_terminal_port_selectors()
        if self.is_real_hardware_mode():
            return self.set_hardware_mode(True)
        return True, f"Saved serial ports: Arm A={port_a}, Arm B={port_b} (applied when Real Operation is enabled)."

    def set_camera_port(self, port: str) -> None:
        """Update the camera device path on the visualization panel."""
        if hasattr(self, "twin_view") and self.twin_view is not None:
            self.twin_view.set_camera_port(port)

    def set_hardware_mode(self, use_real: bool) -> tuple[bool, str]:
        """Switch live backend links between Simulation (FakeArmLink) and Real Operation (SerialArmLink).

        Real Operation strictly attempts Arduino Mega + Protocol 2.1 verification and NEVER falls
        back silently to FakeArmLink if hardware is absent.
        """
        # 1. Stop active program / teleop cleanly before swapping links
        if hasattr(self, "run_program_mode") and hasattr(self.run_program_mode, "runner"):
            try:
                if self.run_program_mode.runner.is_running:
                    self.run_program_mode.runner.stop()
            except Exception:
                pass
        if hasattr(self, "manual_jog_mode") and hasattr(self.manual_jog_mode, "delta_teleop_panel"):
            try:
                ctrl = self.manual_jog_mode.delta_teleop_panel.controller
                if getattr(ctrl, "is_running", False):
                    ctrl.stop()
            except Exception:
                pass

        # 2. Detach listeners and close old links
        for link, handler in list(getattr(self, "_link_listeners", [])):
            try:
                link.remove_listener(handler)
            except Exception:
                pass
        self._link_listeners = []
        for link in list(self.arm_links.values()):
            try:
                link.disconnect()
            except Exception:
                pass

        # 3. Create and connect new links strictly according to requested mode
        new_links: Dict[str, BaseArmLink] = {}
        if not use_real:
            for arm_name in ("arm_a", "arm_b"):
                link = FakeArmLink(arm_name, initial_angles=default_ready_angles(arm_name))
                link.connect()
                new_links[arm_name] = link
            ok = True
            status_msg = "Simulation Mode active (virtual Arm A & Arm B connected)."
        else:
            cfg = get_storage().load_config()
            status_parts = []
            all_ok = True
            for arm_name in ("arm_a", "arm_b"):
                port, baud = self._resolve_serial_port_and_baud(arm_name, cfg)
                link = SerialArmLink(arm_name, port=port, baudrate=baud, verify_firmware=True)
                connected = link.connect()
                new_links[arm_name] = link
                all_ok = all_ok and connected
                label = "Arm A" if arm_name == "arm_a" else "Arm B"
                status_parts.append(f"{label} ({port}): {'Connected' if connected else 'Disconnected'}")
            ok = all_ok
            status_msg = (
                "Real Operation active — " + " | ".join(status_parts)
                if all_ok
                else "Real Operation active (hardware missing — motion blocked): " + " | ".join(status_parts)
            )

        # 4. Rebind gate, UI panels, runners, and listeners
        if hasattr(self, "monitor_mode") and hasattr(self.monitor_mode, "manager"):
            self.monitor_mode.manager.reset_live_state()
        self.arm_links = new_links
        self.gate.replace_arm_links(new_links)
        self._attach_arm_link_listeners()

        for attr in ("twin_view", "terminal_panel", "monitor_mode", "analytics_mode", "run_program_mode"):
            widget = getattr(self, attr, None)
            if widget is not None and hasattr(widget, "arm_links"):
                widget.arm_links = new_links

        if hasattr(self, "manual_jog_mode"):
            self.manual_jog_mode.arm_links = new_links
            if hasattr(self.manual_jog_mode, "jog_panel"):
                jp = self.manual_jog_mode.jog_panel
                jp.arm_links = new_links
                jp.arm_a_widget.arm_links = new_links
                jp.arm_b_widget.arm_links = new_links
            if hasattr(self.manual_jog_mode, "delta_teleop_panel"):
                dtp = self.manual_jog_mode.delta_teleop_panel
                dtp.arm_links = new_links
                dtp.controller.arm_links = new_links

        if hasattr(self, "teach_mode"):
            self.teach_mode.arm_links = new_links
            if hasattr(self.teach_mode, "jog_panel"):
                jp = self.teach_mode.jog_panel
                jp.arm_links = new_links
                jp.arm_a_widget.arm_links = new_links
                jp.arm_b_widget.arm_links = new_links

        if hasattr(self, "run_program_mode") and hasattr(self.run_program_mode, "runner"):
            self.run_program_mode.runner.rebind_links()

        if hasattr(self, "terminal_panel"):
            self._sync_terminal_port_selectors()

        self._update_hardware_mode_badge()
        self._update_arm_state_badge("arm_a", new_links["arm_a"].state)
        self._update_arm_state_badge("arm_b", new_links["arm_b"].state)
        self._log_message(f"[MODE] {status_msg}")
        return ok, status_msg

    def set_camera_fullscreen(self, enabled: bool) -> None:
        """Expand Camera view to true full screen (hiding mode tabs/terminals/chrome) or restore."""
        target = bool(enabled)
        if hasattr(self, "twin_view") and self.twin_view.is_camera_fullscreen() != target:
            self.twin_view.set_camera_fullscreen(target)
            return

        if target == getattr(self, "_camera_fullscreen_active", False):
            return
        self._camera_fullscreen_active = target

        central = self.centralWidget()
        central_layout = central.layout() if central is not None else None

        if target:
            self._camera_fs_saved_state = {
                "was_maximized": self.isMaximized(),
                "was_fullscreen": self.isFullScreen(),
                "ros2_visible": self.twin_view.isVisible() if hasattr(self, "twin_view") else True,
                "mid_sizes": self.middle_splitter.sizes() if hasattr(self, "middle_splitter") else [],
                "vert_sizes": self.main_vertical_splitter.sizes() if hasattr(self, "main_vertical_splitter") else [],
                "toolbar_vis": [(tb, tb.isVisible()) for tb in self.findChildren(QToolBar)],
                "statusbar_vis": self.statusBar().isVisible() if self.statusBar() is not None else True,
            }
            for tb, _ in self._camera_fs_saved_state["toolbar_vis"]:
                tb.hide()
            if self.statusBar() is not None:
                self.statusBar().hide()
            if central_layout is not None:
                central_layout.setContentsMargins(0, 0, 0, 0)
            if hasattr(self, "mode_tabs"):
                self.mode_tabs.hide()
            if hasattr(self, "terminal_panel"):
                self.terminal_panel.hide()
            if hasattr(self, "twin_view"):
                self.twin_view.show()
            self.showFullScreen()
        else:
            saved = getattr(self, "_camera_fs_saved_state", None) or {}
            self._camera_fs_saved_state = None
            if central_layout is not None:
                central_layout.setContentsMargins(12, 8, 12, 8)
            for tb, was_vis in saved.get("toolbar_vis", []):
                tb.setVisible(was_vis)
            if self.statusBar() is not None:
                self.statusBar().setVisible(saved.get("statusbar_vis", True))
            if hasattr(self, "mode_tabs"):
                self.mode_tabs.show()
                self._on_tab_changed(self.mode_tabs.currentIndex())
            elif hasattr(self, "terminal_panel"):
                self.terminal_panel.set_layout_mode(self.terminal_preference)
            if hasattr(self, "twin_view"):
                self.twin_view.setVisible(saved.get("ros2_visible", True))
            if saved.get("was_fullscreen"):
                self.showFullScreen()
            elif saved.get("was_maximized"):
                self.showMaximized()
            else:
                self.showNormal()
            mid_sizes = saved.get("mid_sizes") or []
            vert_sizes = saved.get("vert_sizes") or []
            if mid_sizes and hasattr(self, "middle_splitter"):
                self.middle_splitter.setSizes(mid_sizes)
            if vert_sizes and hasattr(self, "main_vertical_splitter"):
                self.main_vertical_splitter.setSizes(vert_sizes)

    def set_ros2_visible(self, visible: bool) -> None:
        """Toggles the middle ROS2 3D digital twin split screen."""
        if not visible and hasattr(self, "twin_view") and self.twin_view.is_camera_fullscreen():
            self.twin_view.set_camera_fullscreen(False)
        if hasattr(self, "twin_view"):
            self.twin_view.setVisible(visible)
        if hasattr(self, "teach_mode"):
            self.teach_mode.set_ros2_layout(visible)

    def set_terminal_mode(self, mode: str) -> None:
        """Sets lower terminal layout preference: 'four', 'two', or 'none'."""
        self.terminal_preference = mode
        if (
            hasattr(self, "terminal_panel")
            and self.terminal_panel is not None
            and self.mode_tabs.currentIndex() != 2
        ):
            self.terminal_panel.set_layout_mode(mode)

    def _submit_ui_move(self, arm_name: str, cmd: MoveJointsCommand) -> tuple[bool, str]:
        """Check move viability via CommandGate before submitting UI-level moves."""
        suppress_warn = self.gate.is_expert_suppress_warnings_enabled
        skip_danger = self.gate.is_expert_skip_danger_confirm_enabled
        viable, pred_state, pred_dist, reason = self.gate.check_move_viability(
            arm_name, cmd, require_connected=False
        )
        if not viable:
            if not suppress_warn and self.gate.is_predictive_guard_enabled and (
                pred_state == SafetyState.STOP or "Predictive Guard" in reason
            ):
                QMessageBox.warning(self, "Collision Predicted", reason)
            return False, reason

        if not skip_danger and self.gate.is_predictive_guard_enabled and pred_state == SafetyState.DANGER:
            reply = QMessageBox.question(
                self,
                "Danger Zone Warning",
                f"This move enters the DANGER zone (predicted air gap: {pred_dist:.1f} mm).\n"
                "Do you want to proceed anyway?",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if reply != QMessageBox.Yes:
                return False, "Cancelled by operator in DANGER zone warning."

        return self.gate.submit_command(arm_name, cmd)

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
        accepted, reason = self._submit_ui_move(arm_name, cmd)

        if accepted:
            self._log_message(f"[{arm_name.upper()}] Commanded J{joint_id} to {target[idx]:.1f}°")
        else:
            self._log_message(f"[{arm_name.upper()}] Command blocked: {reason}")

    def _on_move_zero(self, arm_name: str) -> None:
        cmd = MoveJointsCommand(joint_angles_deg=[0.0] * 6, speed_deg_s=25.0)
        accepted, reason = self._submit_ui_move(arm_name, cmd)
        if accepted:
            self._log_message(f"[{arm_name.upper()}] Moving all joints to 0.0°")
        else:
            self._log_message(f"[{arm_name.upper()}] Command blocked: {reason}")

    def _log_message(self, text: str) -> None:
        self.terminal_view.appendPlainText(text)

    def _on_tab_changed(self, index: int) -> None:
        """Section 3.1: In Teach mode (index 2), terminals auto-hide to free full height.

        In all other modes, terminals are restored according to user preference.
        """
        if index == 2:
            self.terminal_panel.hide()
        else:
            self.terminal_panel.set_layout_mode(self.terminal_preference)

    def closeEvent(self, event) -> None:
        """Ensures ROS 2 bridge/workspace, listeners, timers, and telemetry are stopped before exit."""
        self._closing = True
        try:
            if hasattr(self, "_gate_listener"):
                self.gate.remove_listener(self._gate_listener)
            for link, handler in getattr(self, "_link_listeners", []):
                link.remove_listener(handler)
        except Exception:
            pass
        try:
            if hasattr(self, "run_program_mode") and hasattr(self.run_program_mode, "cleanup"):
                self.run_program_mode.cleanup()
        except Exception:
            pass
        try:
            if hasattr(self, "ros_bridge") and self.ros_bridge is not None:
                self.ros_bridge.stop()
        except Exception as exc:
            logger.warning(f"Error stopping RosClientBridge during closeEvent: {exc}")
        try:
            if hasattr(self, "twin_view"):
                self.twin_view.close()
        except Exception as exc:
            logger.warning(f"Error stopping ROS 2 workspace during closeEvent: {exc}")
        try:
            if hasattr(self, "_clock_timer"):
                self._clock_timer.stop()
            if hasattr(self, "analytics_mode") and hasattr(self.analytics_mode, "cleanup"):
                self.analytics_mode.cleanup()
        except Exception:
            pass
        try:
            if hasattr(self, "monitor_mode"):
                if hasattr(self.monitor_mode, "_ui_timer"):
                    self.monitor_mode._ui_timer.stop()
                if hasattr(self.monitor_mode, "manager"):
                    self.monitor_mode.manager.stop()
                    self.monitor_mode.db.checkpoint()
        except Exception as exc:
            logger.warning(f"Error during closeEvent telemetry flush: {exc}")
        super().closeEvent(event)
