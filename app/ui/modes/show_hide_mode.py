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
    QFrame,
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


class ShowHideMode(QWidget):
    """Show & Hide customization mode."""

    def __init__(self, main_window: any, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.main_window = main_window

        self._build_ui()
        self._wire_signals()

    def _build_ui(self) -> None:
        outer_layout = QVBoxLayout(self)
        outer_layout.setContentsMargins(8, 8, 8, 8)
        outer_layout.setSpacing(10)

        # Title and Header
        title_box = QVBoxLayout()
        lbl_title = QLabel("Options")
        lbl_title.setStyleSheet("font-size: 16px; font-weight: 800; color: #63b3ed;")
        lbl_subtitle = QLabel(
            "Customize workspace visibility (Show & Hide), layout preferences, and safety guard behavior."
        )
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

        outer_layout.addWidget(self.sub_tabs)

    def _wire_signals(self) -> None:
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

    def _on_predictive_guard_toggled(self, checked: bool) -> None:
        if hasattr(self.main_window, "_on_predictive_guard_toggled"):
            self.main_window._on_predictive_guard_toggled(checked)
        elif hasattr(self.main_window, "gate") and self.main_window.gate is not None:
            self.main_window.gate.set_predictive_guard(checked)

    def _on_expert_mode_toggled(self, checked: bool) -> None:
        for chk in (self.expert_live_drag_chk, self.expert_skip_danger_chk, self.expert_suppress_warn_chk):
            chk.blockSignals(True)
            chk.setChecked(checked)
            chk.blockSignals(False)

        if hasattr(self.main_window, "_on_expert_mode_toggled"):
            self.main_window._on_expert_mode_toggled(checked)
        elif hasattr(self.main_window, "gate") and self.main_window.gate is not None:
            self.main_window.gate.set_expert_mode(checked)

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

    def _on_ros_toggled(self, checked: bool) -> None:
        show_ros = self.radio_ros_show.isChecked()
        if hasattr(self.main_window, "set_ros2_visible"):
            self.main_window.set_ros2_visible(show_ros)
        self._apply_teach_adaptation()

    def _on_term_toggled(self, checked: bool) -> None:
        if not checked:
            return
        if self.radio_term_4.isChecked():
            pref = "four"
        elif self.radio_term_2.isChecked():
            pref = "two"
        else:
            pref = "none"

        if hasattr(self.main_window, "set_terminal_mode"):
            self.main_window.set_terminal_mode(pref)

    def _on_teach_orientation_changed(self, checked: bool) -> None:
        if checked:
            self._apply_teach_adaptation()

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
