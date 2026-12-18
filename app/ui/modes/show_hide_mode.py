"""Mode 6: Show & Hide Settings Mode.

Implements Sections 3 & 4 of UI Specification:
- Screen layout customization.
- ROS2 3D digital twin visibility toggle (50/50 split vs full-width mode view).
- Lower terminal panel preference (4 Terminals, 2 Terminals, or Hide All).
- Automated layout adaptation controls for Teach Mode.
- External RViz2 process launch management.
"""

from __future__ import annotations

import logging
from typing import Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QRadioButton,
    QScrollArea,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

logger = logging.getLogger(__name__)

from app.core.storage import (
    get_storage,
    list_available_camera_ports,
    list_available_serial_ports,
)


class ShowHideMode(QWidget):
    """Show & Hide customization mode."""

    def __init__(self, main_window: any, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.main_window = main_window
        self._restoring_options = True

        self._build_ui()
        self._restore_saved_options()
        self._wire_signals()
        self._restoring_options = False

    def _build_ui(self) -> None:
        outer_layout = QVBoxLayout(self)
        outer_layout.setContentsMargins(8, 8, 8, 8)
        outer_layout.setSpacing(10)

        # Title and Header
        title_box = QVBoxLayout()
        lbl_title = QLabel("Options")
        lbl_title.setStyleSheet("font-size: 16px; font-weight: 800; color: #63b3ed;")
        lbl_subtitle = QLabel(
            "Customize workspace visibility (Show & Hide), safety guard behavior, and hardware/port connections (saved automatically)."
        )
        lbl_subtitle.setWordWrap(True)
        lbl_subtitle.setStyleSheet("color: #a0aec0; font-size: 12px;")
        title_box.addWidget(lbl_title)
        title_box.addWidget(lbl_subtitle)
        outer_layout.addLayout(title_box)

        self.sub_tabs = QTabWidget()
        self.sub_tabs.setDocumentMode(True)

        # ======================================================================
        # Tab 1: Show & Hide
        # ======================================================================
        from app.ui.theme import configure_scroll_area

        scroll_show_hide = QScrollArea()
        scroll_show_hide.setWidgetResizable(True)
        configure_scroll_area(scroll_show_hide)

        show_hide_container = QWidget()
        show_hide_layout = QVBoxLayout(show_hide_container)
        show_hide_layout.setContentsMargins(8, 10, 8, 10)
        show_hide_layout.setSpacing(12)

        # Group 1: ROS2 3D Digital Twin Visibility
        grp_ros = QGroupBox("Middle Screen: ROS2 3D Digital Twin View")
        layout_ros = QVBoxLayout(grp_ros)
        layout_ros.setSpacing(8)

        self.radio_ros_show = QRadioButton("Show ROS2 3D Digital Twin (Split Screen 50/50)")
        self.radio_ros_hide = QRadioButton("Hide ROS2 3D Digital Twin (Full Width Mode Area)")
        self.radio_ros_show.setChecked(True)

        self.grp_ros_btn = QButtonGroup(self)
        self.grp_ros_btn.addButton(self.radio_ros_show)
        self.grp_ros_btn.addButton(self.radio_ros_hide)

        layout_ros.addWidget(self.radio_ros_show)
        layout_ros.addWidget(self.radio_ros_hide)

        # RViz2 Launcher action row
        row_rviz = QHBoxLayout()
        row_rviz.addWidget(QLabel("External 3D Visualizer:"))
        self.btn_rviz_toggle = QPushButton("Launch External RViz2 Window")
        self.btn_rviz_toggle.setStyleSheet("background-color: #2b6cb0; padding: 4px 12px; font-weight: 700;")
        self.btn_rviz_toggle.clicked.connect(self._toggle_rviz)
        row_rviz.addWidget(self.btn_rviz_toggle)
        row_rviz.addStretch()
        layout_ros.addLayout(row_rviz)

        show_hide_layout.addWidget(grp_ros)

        # Group 2: Lower Panel Quad-Terminal Preferences
        grp_term = QGroupBox("Lower Panel: Serial Terminal Stream Views")
        layout_term = QVBoxLayout(grp_term)
        layout_term.setSpacing(8)

        self.radio_term_4 = QRadioButton("4 Terminals (2 CLI Senders + 2 Telemetry Receivers) — Standard Default")
        self.radio_term_2 = QRadioButton("2 Terminals (Arm A & Arm B Telemetry Receivers Only)")
        self.radio_term_0 = QRadioButton("Hide All Terminals (Maximum Vertical Workspace)")
        self.radio_term_4.setChecked(True)

        self.grp_term_btn = QButtonGroup(self)
        self.grp_term_btn.addButton(self.radio_term_4)
        self.grp_term_btn.addButton(self.radio_term_2)
        self.grp_term_btn.addButton(self.radio_term_0)

        layout_term.addWidget(self.radio_term_4)
        layout_term.addWidget(self.radio_term_2)
        layout_term.addWidget(self.radio_term_0)

        # Automatic Teach Mode Note Banner (Section 3.1 & 4 of spec)
        banner_frame = QFrame()
        banner_frame.setStyleSheet(
            "background-color: #1a202c; border-left: 4px solid #4299e1; "
            "border-radius: 4px; padding: 8px 12px;"
        )
        banner_layout = QVBoxLayout(banner_frame)
        banner_layout.setContentsMargins(0, 0, 0, 0)
        lbl_note_title = QLabel("ℹ️ Automatic Behavior in Teach Mode:")
        lbl_note_title.setStyleSheet("font-weight: 700; color: #63b3ed; font-size: 11px;")
        lbl_note_body = QLabel(
            "In Teach Mode, the lower terminals are automatically hidden regardless of the preference selected "
            "above to provide maximum screen height for command sequencing, point retaking, and deadlock verification. "
            "When switching back to any other mode tab (Monitor, Manual Jog, Run Program, Analytics), your selected "
            "terminal layout is instantly restored."
        )
        lbl_note_body.setWordWrap(True)
        lbl_note_body.setStyleSheet("color: #cbd5e0; font-size: 11px;")
        banner_layout.addWidget(lbl_note_title)
        banner_layout.addWidget(lbl_note_body)
        layout_term.addWidget(banner_frame)

        show_hide_layout.addWidget(grp_term)

        # Group 3: Teach Mode Dynamic Layout Adaptation
        grp_teach_layout = QGroupBox("Teach Mode Dynamic Adaptation")
        layout_teach = QVBoxLayout(grp_teach_layout)
        layout_teach.setSpacing(6)

        self.radio_teach_auto = QRadioButton(
            "Automatic (Stacked layout when ROS2 view is shown; Side-by-Side layout when ROS2 view is hidden)"
        )
        self.radio_teach_side = QRadioButton("Force Side-by-Side (Commands on Left, Embedded Jog on Right)")
        self.radio_teach_stack = QRadioButton("Force Vertical Stack (Commands on Top, Embedded Jog on Bottom)")
        self.radio_teach_auto.setChecked(True)

        self.grp_teach_btn = QButtonGroup(self)
        self.grp_teach_btn.addButton(self.radio_teach_auto)
        self.grp_teach_btn.addButton(self.radio_teach_side)
        self.grp_teach_btn.addButton(self.radio_teach_stack)

        layout_teach.addWidget(self.radio_teach_auto)
        layout_teach.addWidget(self.radio_teach_side)
        layout_teach.addWidget(self.radio_teach_stack)

        show_hide_layout.addWidget(grp_teach_layout)

        # Action Buttons Row: Reset to Default
        action_row = QHBoxLayout()
        self.btn_reset_defaults = QPushButton("Reset Layout to Defaults")
        self.btn_reset_defaults.setStyleSheet("padding: 6px 16px; font-weight: 700;")
        self.btn_reset_defaults.clicked.connect(self._reset_defaults)
        action_row.addWidget(self.btn_reset_defaults)
        action_row.addStretch()
        show_hide_layout.addLayout(action_row)
        show_hide_layout.addStretch()

        scroll_show_hide.setWidget(show_hide_container)
        self.sub_tabs.addTab(scroll_show_hide, "Show & Hide")

        # ======================================================================
        # Tab 2: Safety Options
        # ======================================================================
        scroll_safety = QScrollArea()
        scroll_safety.setWidgetResizable(True)
        configure_scroll_area(scroll_safety)

        safety_container = QWidget()
        safety_tab_layout = QVBoxLayout(safety_container)
        safety_tab_layout.setContentsMargins(8, 10, 8, 10)
        safety_tab_layout.setSpacing(12)

        section_safety = QGroupBox("Collision & Predictive Guard")
        section_safety.setStyleSheet("QGroupBox { font-weight: 700; font-size: 13px; color: #90cdf4; }")
        safety_layout = QVBoxLayout(section_safety)
        safety_layout.setSpacing(8)

        self.predictive_guard_chk = QCheckBox(
            "Predictive Guard (Pre-check target poses & jogs before moving; blocks collisions and confirms danger moves)"
        )
        is_guard_on = True
        if hasattr(self.main_window, "gate") and self.main_window.gate is not None:
            is_guard_on = self.main_window.gate.is_predictive_guard_enabled
        self.predictive_guard_chk.setChecked(is_guard_on)
        self.predictive_guard_chk.setToolTip(
            "Predictive Guard Permissions & Behavior:\n"
            "• Pre-checks target joint poses, 0.2s jog lookahead, Home, and symmetric follower moves before dispatching.\n"
            "• Blocks moves predicted to enter COLLISION (≤50 mm air gap) before hardware moves.\n"
            "• Automatically scales speed down in CLOSE (0.6×, ≤150 mm) and DANGER (0.8×, ≤90 mm) zones.\n"
            "• Requests confirmation before moving into the DANGER zone (unless Expert Mode is enabled)."
        )
        self.predictive_guard_chk.setStyleSheet("color: #e2e8f0; font-weight: 600; font-size: 12px;")
        safety_layout.addWidget(self.predictive_guard_chk)

        self.expert_mode_chk = QCheckBox(
            "Expert Mode (Live Slider Drag & Direct Unprompted Control without Warnings)"
        )
        gate = getattr(self.main_window, "gate", None)
        is_expert_on = gate.is_expert_mode_enabled if gate is not None else False
        self.expert_mode_chk.setChecked(is_expert_on)
        self.expert_mode_chk.setToolTip(
            "Expert Mode Permissions (master switch — customize each ability below):\n"
            "• Live Slider Drag (25 Hz): Joint sliders stream motion continuously while dragging instead of waiting for mouse release.\n"
            "• Skip Danger Zone Confirmations: Moves entering the DANGER zone (50–90 mm) execute immediately without confirmation popups.\n"
            "• Suppress Modal Warning Popups: Rejected/blocked moves are logged silently without interrupting control with warning dialogs.\n\n"
            "Safety Note: Hardware E-Stop and Predictive Guard collision STOP (≤50 mm) remain enforced unless Predictive Guard is unchecked."
        )
        self.expert_mode_chk.setStyleSheet("color: #fbd38d; font-weight: 700; font-size: 12px;")
        safety_layout.addWidget(self.expert_mode_chk)

        # Indented per-capability checkboxes under Expert Mode
        self.expert_caps_container = QWidget()
        caps_layout = QVBoxLayout(self.expert_caps_container)
        caps_layout.setContentsMargins(24, 2, 0, 4)
        caps_layout.setSpacing(6)

        self.expert_live_drag_chk = QCheckBox("Live Slider Drag (25 Hz continuous motion while dragging)")
        self.expert_live_drag_chk.setChecked(gate.is_expert_live_drag_enabled if gate is not None else False)
        self.expert_live_drag_chk.setToolTip(
            "Permission: Streams joint slider movements at 25 Hz while dragging instead of waiting for slider release."
        )
        self.expert_live_drag_chk.setStyleSheet("color: #e2e8f0; font-size: 11px;")

        self.expert_skip_danger_chk = QCheckBox("Skip Danger Zone Confirmation Popups (50–90 mm)")
        self.expert_skip_danger_chk.setChecked(
            gate.is_expert_skip_danger_confirm_enabled if gate is not None else False
        )
        self.expert_skip_danger_chk.setToolTip(
            "Permission: Executes moves entering the DANGER zone (50–90 mm air gap) directly without asking for confirmation."
        )
        self.expert_skip_danger_chk.setStyleSheet("color: #e2e8f0; font-size: 11px;")

        self.expert_suppress_warn_chk = QCheckBox("Suppress Blocking Warning Popups")
        self.expert_suppress_warn_chk.setChecked(
            gate.is_expert_suppress_warnings_enabled if gate is not None else False
        )
        self.expert_suppress_warn_chk.setToolTip(
            "Permission: Logs blocked/collision-rejected moves quietly instead of interrupting control with modal warning dialogs."
        )
        self.expert_suppress_warn_chk.setStyleSheet("color: #e2e8f0; font-size: 11px;")

        caps_layout.addWidget(self.expert_live_drag_chk)
        caps_layout.addWidget(self.expert_skip_danger_chk)
        caps_layout.addWidget(self.expert_suppress_warn_chk)
        safety_layout.addWidget(self.expert_caps_container)

        safety_tab_layout.addWidget(section_safety)
        safety_tab_layout.addStretch()

        scroll_safety.setWidget(safety_container)
        self.sub_tabs.addTab(scroll_safety, "Safety Options")

        # ======================================================================
        # Tab 3: Hardware & Ports (Simulation / Real Mode & Arm A / Arm B / Camera Ports)
        # ======================================================================
        scroll_hw = QScrollArea()
        scroll_hw.setWidgetResizable(True)
        configure_scroll_area(scroll_hw)

        hw_container = QWidget()
        hw_tab_layout = QVBoxLayout(hw_container)
        hw_tab_layout.setContentsMargins(8, 10, 8, 10)
        hw_tab_layout.setSpacing(12)

        # Group 1: Operation Mode
        grp_hw = QGroupBox("Operation Mode: Simulation vs. Real Hardware")
        grp_hw.setStyleSheet("QGroupBox { font-weight: 700; font-size: 13px; color: #90cdf4; }")
        hw_layout = QVBoxLayout(grp_hw)
        hw_layout.setSpacing(8)

        self.radio_mode_sim = QRadioButton("Simulation Mode (Software Virtual Arms — No Hardware Required)")
        self.radio_mode_real = QRadioButton("Real Operation (Physical Arduino Mega + Protocol 2.1 Firmware Only)")
        self.grp_hw_btn = QButtonGroup(self)
        self.grp_hw_btn.addButton(self.radio_mode_sim)
        self.grp_hw_btn.addButton(self.radio_mode_real)
        hw_layout.addWidget(self.radio_mode_sim)
        hw_layout.addWidget(self.radio_mode_real)

        hw_action_row = QHBoxLayout()
        self.btn_reconnect_hw = QPushButton("Reconnect Real Hardware")
        self.btn_reconnect_hw.setStyleSheet("background-color: #2b6cb0; padding: 4px 12px; font-weight: 700;")
        self.btn_reconnect_hw.clicked.connect(self._on_reconnect_hardware)
        hw_action_row.addWidget(self.btn_reconnect_hw)
        hw_action_row.addStretch()
        hw_layout.addLayout(hw_action_row)

        self.lbl_hw_status = QLabel("")
        self.lbl_hw_status.setWordWrap(True)
        self.lbl_hw_status.setStyleSheet("color: #cbd5e0; font-size: 11px;")
        hw_layout.addWidget(self.lbl_hw_status)

        hw_tab_layout.addWidget(grp_hw)

        # Group 2: Device Ports (Arm A, Arm B & Camera)
        grp_ports = QGroupBox("Hardware Ports (Arm A, Arm B & Camera)")
        grp_ports.setStyleSheet("QGroupBox { font-weight: 700; font-size: 13px; color: #90cdf4; }")
        ports_layout = QVBoxLayout(grp_ports)
        ports_layout.setSpacing(8)

        ports_grid = QGridLayout()
        ports_grid.setContentsMargins(0, 2, 0, 2)
        ports_grid.setHorizontalSpacing(10)
        ports_grid.setVerticalSpacing(8)

        def _make_port_combo(tip: str) -> QComboBox:
            cb = QComboBox()
            cb.setEditable(True)
            cb.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
            cb.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            cb.setMinimumContentsLength(16)
            cb.setToolTip(tip)
            return cb

        self.combo_port_a = _make_port_combo("Select or enter serial port for Arm A (e.g. /dev/ttyACM0)")
        self.combo_port_b = _make_port_combo("Select or enter serial port for Arm B (e.g. /dev/ttyACM1)")
        self.combo_camera_port = _make_port_combo("Select or enter camera device for Live Camera view (e.g. /dev/video0)")

        self.btn_refresh_ports = QPushButton("Refresh Ports")
        self.btn_refresh_ports.setStyleSheet("padding: 4px 12px; font-weight: 600;")
        self.btn_refresh_ports.setToolTip("Re-scan available USB serial ports and camera devices")
        self.btn_refresh_ports.clicked.connect(lambda: self.refresh_ports(preserve_selection=True))

        ports_grid.addWidget(QLabel("Arm A Serial Port:"), 0, 0)
        ports_grid.addWidget(self.combo_port_a, 0, 1)
        ports_grid.addWidget(QLabel("Arm B Serial Port:"), 1, 0)
        ports_grid.addWidget(self.combo_port_b, 1, 1)
        ports_grid.addWidget(QLabel("Camera Port:"), 2, 0)
        ports_grid.addWidget(self.combo_camera_port, 2, 1)
        ports_grid.setColumnStretch(1, 1)
        ports_layout.addLayout(ports_grid)

        ports_btn_row = QHBoxLayout()
        ports_btn_row.addWidget(self.btn_refresh_ports)
        ports_btn_row.addStretch()
        ports_layout.addLayout(ports_btn_row)

        hw_tab_layout.addWidget(grp_ports)
        hw_tab_layout.addStretch()

        scroll_hw.setWidget(hw_container)
        self.sub_tabs.addTab(scroll_hw, "Hardware & Ports")

        outer_layout.addWidget(self.sub_tabs)

    def _wire_signals(self) -> None:
        self.radio_mode_sim.toggled.connect(self._on_hardware_mode_toggled)
        self.radio_mode_real.toggled.connect(self._on_hardware_mode_toggled)
        self.combo_port_a.activated.connect(lambda _: self._on_serial_ports_changed())
        self.combo_port_b.activated.connect(lambda _: self._on_serial_ports_changed())
        self.combo_camera_port.activated.connect(lambda _: self._on_camera_port_changed())
        if self.combo_port_a.lineEdit() is not None:
            self.combo_port_a.lineEdit().editingFinished.connect(self._on_serial_ports_changed)
        if self.combo_port_b.lineEdit() is not None:
            self.combo_port_b.lineEdit().editingFinished.connect(self._on_serial_ports_changed)
        if self.combo_camera_port.lineEdit() is not None:
            self.combo_camera_port.lineEdit().editingFinished.connect(self._on_camera_port_changed)
        self.radio_ros_show.toggled.connect(self._on_ros_toggled)
        self.radio_term_4.toggled.connect(self._on_term_toggled)
        self.radio_term_2.toggled.connect(self._on_term_toggled)
        self.radio_term_0.toggled.connect(self._on_term_toggled)
        self.radio_teach_auto.toggled.connect(self._on_teach_orientation_changed)
        self.radio_teach_side.toggled.connect(self._on_teach_orientation_changed)
        self.radio_teach_stack.toggled.connect(self._on_teach_orientation_changed)
        self.predictive_guard_chk.toggled.connect(self._on_predictive_guard_toggled)
        self.expert_mode_chk.toggled.connect(self._on_expert_mode_toggled)
        self.expert_live_drag_chk.toggled.connect(
            lambda checked: self._on_expert_capability_toggled("live_drag", checked)
        )
        self.expert_skip_danger_chk.toggled.connect(
            lambda checked: self._on_expert_capability_toggled("skip_danger_confirm", checked)
        )
        self.expert_suppress_warn_chk.toggled.connect(
            lambda checked: self._on_expert_capability_toggled("suppress_warnings", checked)
        )

    def _current_terminal_pref(self) -> str:
        if self.radio_term_4.isChecked():
            return "four"
        if self.radio_term_2.isChecked():
            return "two"
        return "none"

    def _current_teach_layout_pref(self) -> str:
        if self.radio_teach_side.isChecked():
            return "side"
        if self.radio_teach_stack.isChecked():
            return "stack"
        return "auto"

    def _persist_options(self) -> None:
        if getattr(self, "_restoring_options", False):
            return
        payload = {
            "hardware_mode": "real" if self.radio_mode_real.isChecked() else "sim",
            "camera_port": self.combo_camera_port.currentText().strip() or "/dev/video0",
            "show_ros2_twin": self.radio_ros_show.isChecked(),
            "terminal_mode": self._current_terminal_pref(),
            "teach_layout": self._current_teach_layout_pref(),
            "predictive_guard": self.predictive_guard_chk.isChecked(),
            "expert_mode": self.expert_mode_chk.isChecked(),
            "expert_live_drag": self.expert_live_drag_chk.isChecked(),
            "expert_skip_danger_confirm": self.expert_skip_danger_chk.isChecked(),
            "expert_suppress_warnings": self.expert_suppress_warn_chk.isChecked(),
        }
        try:
            get_storage().save_options(payload)
        except Exception as exc:
            logger.warning(f"Failed to persist options: {exc}")

    @staticmethod
    def _populate_combo(combo: QComboBox, items: list[str], selected: str) -> None:
        combo.blockSignals(True)
        merged = list(items)
        if selected and selected not in merged:
            merged.insert(0, selected)
        combo.clear()
        combo.addItems(merged)
        idx = combo.findText(selected)
        if idx >= 0:
            combo.setCurrentIndex(idx)
        else:
            combo.setEditText(selected)
        combo.blockSignals(False)

    def refresh_ports(self, preserve_selection: bool = True) -> None:
        """Populate Arm A, Arm B, and Camera port dropdowns from live hardware + saved config."""
        storage = get_storage()
        saved_serial = storage.load_serial_ports()
        saved_cam = str(storage.load_options().get("camera_port", "/dev/video0")).strip() or "/dev/video0"

        sel_a = self.combo_port_a.currentText().strip() if preserve_selection and self.combo_port_a.currentText().strip() else saved_serial["arm_a"]
        sel_b = self.combo_port_b.currentText().strip() if preserve_selection and self.combo_port_b.currentText().strip() else saved_serial["arm_b"]
        sel_cam = self.combo_camera_port.currentText().strip() if preserve_selection and self.combo_camera_port.currentText().strip() else saved_cam

        serial_items = list_available_serial_ports(extra_ports=[sel_a, sel_b, saved_serial["arm_a"], saved_serial["arm_b"]])
        cam_items = list_available_camera_ports(extra_ports=[sel_cam, saved_cam])

        self._populate_combo(self.combo_port_a, serial_items, sel_a)
        self._populate_combo(self.combo_port_b, serial_items, sel_b)
        self._populate_combo(self.combo_camera_port, cam_items, sel_cam)

    def sync_port_combos_from_storage(self) -> None:
        """Sync Arm A/B and Camera combo selections with persisted storage without firing saves."""
        self.refresh_ports(preserve_selection=False)

    def _on_serial_ports_changed(self) -> None:
        if getattr(self, "_restoring_options", False):
            return
        port_a = self.combo_port_a.currentText().strip() or "/dev/ttyACM0"
        port_b = self.combo_port_b.currentText().strip() or "/dev/ttyACM1"
        saved = get_storage().load_serial_ports()
        if port_a == saved["arm_a"] and port_b == saved["arm_b"]:
            return
        if hasattr(self.main_window, "set_serial_ports"):
            _, msg = self.main_window.set_serial_ports(port_a, port_b)
            if self.radio_mode_real.isChecked():
                self._sync_hardware_status_label(msg)
        else:
            get_storage().save_serial_ports(arm_a_port=port_a, arm_b_port=port_b)

    def _on_camera_port_changed(self) -> None:
        if getattr(self, "_restoring_options", False):
            return
        cam_port = self.combo_camera_port.currentText().strip() or "/dev/video0"
        if hasattr(self.main_window, "set_camera_port"):
            self.main_window.set_camera_port(cam_port)
        self._persist_options()

    def _restore_saved_options(self) -> None:
        """Apply persisted Options settings on startup and reflect active hardware mode."""
        self.refresh_ports(preserve_selection=False)
        try:
            opts = get_storage().load_options()
        except Exception:
            opts = {}

        cam_port = str(opts.get("camera_port", "/dev/video0")).strip() or "/dev/video0"
        if hasattr(self.main_window, "set_camera_port"):
            self.main_window.set_camera_port(cam_port)

        show_ros = bool(opts.get("show_ros2_twin", True))
        term_mode = str(opts.get("terminal_mode", "four"))
        teach_layout = str(opts.get("teach_layout", "auto"))
        pred_guard = bool(opts.get("predictive_guard", True))
        exp_live = bool(opts.get("expert_live_drag", False))
        exp_skip = bool(opts.get("expert_skip_danger_confirm", False))
        exp_supp = bool(opts.get("expert_suppress_warnings", False))
        exp_mode = bool(opts.get("expert_mode", False)) or exp_live or exp_skip or exp_supp

        widgets = [
            self.radio_mode_sim,
            self.radio_mode_real,
            self.radio_ros_show,
            self.radio_ros_hide,
            self.radio_term_4,
            self.radio_term_2,
            self.radio_term_0,
            self.radio_teach_auto,
            self.radio_teach_side,
            self.radio_teach_stack,
            self.predictive_guard_chk,
            self.expert_mode_chk,
            self.expert_live_drag_chk,
            self.expert_skip_danger_chk,
            self.expert_suppress_warn_chk,
        ]
        for w in widgets:
            w.blockSignals(True)

        if show_ros:
            self.radio_ros_show.setChecked(True)
        else:
            self.radio_ros_hide.setChecked(True)

        if term_mode == "two":
            self.radio_term_2.setChecked(True)
        elif term_mode == "none":
            self.radio_term_0.setChecked(True)
        else:
            self.radio_term_4.setChecked(True)

        if teach_layout == "side":
            self.radio_teach_side.setChecked(True)
        elif teach_layout == "stack":
            self.radio_teach_stack.setChecked(True)
        else:
            self.radio_teach_auto.setChecked(True)

        self.predictive_guard_chk.setChecked(pred_guard)
        self.expert_live_drag_chk.setChecked(exp_live)
        self.expert_skip_danger_chk.setChecked(exp_skip)
        self.expert_suppress_warn_chk.setChecked(exp_supp)
        self.expert_mode_chk.setChecked(exp_mode)

        is_real = (
            self.main_window.is_real_hardware_mode()
            if hasattr(self.main_window, "is_real_hardware_mode")
            else str(opts.get("hardware_mode", "real")).lower() == "real"
        )
        if is_real:
            self.radio_mode_real.setChecked(True)
        else:
            self.radio_mode_sim.setChecked(True)

        for w in widgets:
            w.blockSignals(False)

        # Apply restored layout/safety state to MainWindow & CommandGate
        if hasattr(self.main_window, "set_ros2_visible"):
            self.main_window.set_ros2_visible(show_ros)
        if hasattr(self.main_window, "set_terminal_mode"):
            self.main_window.set_terminal_mode(term_mode if term_mode in ("four", "two", "none") else "four")
        self._apply_teach_adaptation()

        gate = getattr(self.main_window, "gate", None)
        if gate is not None:
            gate.set_predictive_guard(pred_guard)
            gate.set_expert_capability("live_drag", exp_live)
            gate.set_expert_capability("skip_danger_confirm", exp_skip)
            gate.set_expert_capability("suppress_warnings", exp_supp)

        self._sync_hardware_status_label()

    def _sync_hardware_status_label(self, override_msg: Optional[str] = None) -> None:
        is_real = self.radio_mode_real.isChecked()
        self.btn_reconnect_hw.setEnabled(is_real)
        if override_msg:
            self.lbl_hw_status.setText(override_msg)
            self.lbl_hw_status.setStyleSheet(
                "color: #68d391; font-size: 11px;"
                if ("Connected" in override_msg or "Simulation" in override_msg) and "Disconnected" not in override_msg
                else "color: #feb2b2; font-size: 11px;"
            )
            return

        if not is_real:
            self.lbl_hw_status.setText("Active: Simulation Mode (Virtual Arm A & Arm B connected; no Arduino hardware required).")
            self.lbl_hw_status.setStyleSheet("color: #90cdf4; font-size: 11px;")
            return

        links = getattr(self.main_window, "arm_links", {}) or {}
        conn_a = bool(links.get("arm_a") and links["arm_a"].is_connected)
        conn_b = bool(links.get("arm_b") and links["arm_b"].is_connected)
        if conn_a and conn_b:
            self.lbl_hw_status.setText("Active: Real Operation — Arm A & Arm B connected (Protocol 2.1 verified).")
            self.lbl_hw_status.setStyleSheet("color: #68d391; font-size: 11px;")
        else:
            self.lbl_hw_status.setText(
                f"Active: Real Operation — Hardware missing (Arm A connected={conn_a}, Arm B connected={conn_b}). Motion blocked until Arduino Mega connects."
            )
            self.lbl_hw_status.setStyleSheet("color: #feb2b2; font-size: 11px;")

    def _on_hardware_mode_toggled(self, checked: bool) -> None:
        if not checked or getattr(self, "_restoring_options", False):
            return
        use_real = self.radio_mode_real.isChecked()
        status_msg = None
        if hasattr(self.main_window, "set_hardware_mode"):
            _, status_msg = self.main_window.set_hardware_mode(use_real)
        self._sync_hardware_status_label(status_msg)
        self._persist_options()

    def _on_reconnect_hardware(self) -> None:
        if not self.radio_mode_real.isChecked():
            return
        status_msg = None
        if hasattr(self.main_window, "set_hardware_mode"):
            _, status_msg = self.main_window.set_hardware_mode(True)
        self._sync_hardware_status_label(status_msg)

    def _on_predictive_guard_toggled(self, checked: bool) -> None:
        if hasattr(self.main_window, "_on_predictive_guard_toggled"):
            self.main_window._on_predictive_guard_toggled(checked)
        elif hasattr(self.main_window, "gate") and self.main_window.gate is not None:
            self.main_window.gate.set_predictive_guard(checked)
        self._persist_options()

    def _on_expert_mode_toggled(self, checked: bool) -> None:
        for chk in (self.expert_live_drag_chk, self.expert_skip_danger_chk, self.expert_suppress_warn_chk):
            chk.blockSignals(True)
            chk.setChecked(checked)
            chk.blockSignals(False)

        if hasattr(self.main_window, "_on_expert_mode_toggled"):
            self.main_window._on_expert_mode_toggled(checked)
        elif hasattr(self.main_window, "gate") and self.main_window.gate is not None:
            self.main_window.gate.set_expert_mode(checked)
        self._persist_options()

    def _on_expert_capability_toggled(self, capability: str, checked: bool) -> None:
        if hasattr(self.main_window, "_on_expert_capability_toggled"):
            self.main_window._on_expert_capability_toggled(capability, checked)
        elif hasattr(self.main_window, "gate") and self.main_window.gate is not None:
            self.main_window.gate.set_expert_capability(capability, checked)

        any_on = (
            self.expert_live_drag_chk.isChecked()
            or self.expert_skip_danger_chk.isChecked()
            or self.expert_suppress_warn_chk.isChecked()
        )
        if any_on != self.expert_mode_chk.isChecked():
            self.expert_mode_chk.blockSignals(True)
            self.expert_mode_chk.setChecked(any_on)
            self.expert_mode_chk.blockSignals(False)
        self._persist_options()

    def _on_ros_toggled(self, checked: bool) -> None:
        show_ros = self.radio_ros_show.isChecked()
        if hasattr(self.main_window, "set_ros2_visible"):
            self.main_window.set_ros2_visible(show_ros)
        self._apply_teach_adaptation()
        self._persist_options()

    def _on_term_toggled(self, checked: bool) -> None:
        if not checked:
            return
        pref = self._current_terminal_pref()
        if hasattr(self.main_window, "set_terminal_mode"):
            self.main_window.set_terminal_mode(pref)
        self._persist_options()

    def _on_teach_orientation_changed(self, checked: bool) -> None:
        if checked:
            self._apply_teach_adaptation()
            self._persist_options()

    def _apply_teach_adaptation(self) -> None:
        if not hasattr(self.main_window, "teach_mode"):
            return
        teach_mode = self.main_window.teach_mode
        if self.radio_teach_side.isChecked():
            teach_mode.content_splitter.setOrientation(Qt.Horizontal)
        elif self.radio_teach_stack.isChecked():
            teach_mode.content_splitter.setOrientation(Qt.Vertical)
        else:
            # Automatic: if ROS2 is shown, vertical; if hidden, horizontal
            show_ros = self.radio_ros_show.isChecked()
            teach_mode.content_splitter.setOrientation(Qt.Vertical if show_ros else Qt.Horizontal)

    def _toggle_rviz(self) -> None:
        if hasattr(self.main_window, "twin_view"):
            self.main_window.twin_view._toggle_rviz()
            self._sync_rviz_button()

    def _sync_rviz_button(self, is_active: Optional[bool] = None) -> None:
        if not hasattr(self.main_window, "twin_view"):
            return
        if is_active is None:
            is_active = (
                self.main_window.twin_view._rviz_process is not None and
                self.main_window.twin_view._rviz_process.poll() is None
            )
        self.btn_rviz_toggle.setText("Stop RViz2 Workspace" if is_active else "Launch RViz2 Workspace")
        self.btn_rviz_toggle.setStyleSheet(
            "background-color: #742a2a; padding: 4px 12px; font-weight: 700;"
            if is_active else
            "background-color: #2b6cb0; padding: 4px 12px; font-weight: 700;"
        )

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self._sync_rviz_button()

    def _reset_defaults(self) -> None:
        self.radio_ros_show.setChecked(True)
        self.radio_term_4.setChecked(True)
        self.radio_teach_auto.setChecked(True)
        self._on_ros_toggled(True)
        self._on_term_toggled(True)
        self._apply_teach_adaptation()
