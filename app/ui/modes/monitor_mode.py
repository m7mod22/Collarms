"""Mode 1: Monitor Mode.

Implements Section 1 of UI Specification:
- Sub-tab 1: Monitoring numbers
  - Total current power consumption per arm (not sum of both).
  - Power, current (A), temperature (°C), torque (Nm), expected health & maintenance for each of the 12 motors.
- Sub-tab 2: Monitoring graphs
  - 6 motor graphs per arm + 1 total power graph under them.
  - Info type selector: Ampere, Temperature, Power.
  - Timeline selector: Last 6 months, Last 3 months, Last month, Last week, Last day, Last hour, Last 10 minutes, Last minute, Last program cycle.
  - Last program cycle: 3-cycle overlay (full, medium, dim intensity) via SQLite history.db.
"""

from __future__ import annotations

import logging
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Dict, List, Optional

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QTimer, Qt, Slot
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink, FakeArmLink
from app.core.gate import CommandGate
from app.core.protocol import EnvironmentResponse, LostStepsResponse, PositionResponse
from app.core.storage import StorageManager
from app.core.telemetry import (
    MotorHealthStatus,
    MotorTelemetrySample,
    SystemDiagnosisReport,
    SystemHealthStatus,
    TelemetryDatabase,
    TelemetryManager,
    evaluate_motor_health,
    load_monitoring_limits,
)

logger = logging.getLogger(__name__)

# Configure pyqtgraph styling
pg.setConfigOption("background", "#121318")
pg.setConfigOption("foreground", "#a0aec0")

TIMELINE_X_SPECS: Dict[str, Dict[str, Any]] = {
    "Last minute": {"divisor": 1.0, "x_min": -60.0, "label": "Time relative to now (s)"},
    "Last 10 minutes": {"divisor": 60.0, "x_min": -10.0, "label": "Time relative to now (min)"},
    "Last hour": {"divisor": 60.0, "x_min": -60.0, "label": "Time relative to now (min)"},
    "Last day": {"divisor": 3600.0, "x_min": -24.0, "label": "Time relative to now (hours)"},
    "Last week": {"divisor": 86400.0, "x_min": -7.0, "label": "Time relative to now (days)"},
    "Last month": {"divisor": 86400.0, "x_min": -30.0, "label": "Time relative to now (days)"},
    "Last 3 months": {"divisor": 86400.0, "x_min": -90.0, "label": "Time relative to now (days)"},
    "Last 6 months": {"divisor": 86400.0, "x_min": -180.0, "label": "Time relative to now (days)"},
}


class MotorCardWidget(QFrame):
    """Card showing telemetry metrics for a single motor."""

    def __init__(self, motor_id: int, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.motor_id = motor_id
        self.setObjectName("motorCard")
        self.setMinimumHeight(148)
        self.setMinimumWidth(240)
        self.setStyleSheet(
            "QFrame#motorCard { background-color: #1a202c; border: 1px solid #2d3748; "
            "border-radius: 8px; padding: 4px; }"
        )

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(5)

        # Header with Title and Health Badge
        hdr = QHBoxLayout()
        lbl_title = QLabel(f"Joint {motor_id}")
        lbl_title.setStyleSheet("font-weight: 800; font-size: 13px; color: #63b3ed;")
        hdr.addWidget(lbl_title)
        hdr.addStretch()

        self.lbl_health = QLabel("PERFECT")
        self.lbl_health.setAlignment(Qt.AlignCenter)
        self.lbl_health.setStyleSheet(
            "background-color: #1c4532; color: #48bb78; border-radius: 4px; padding: 2px 8px; font-weight: 800; font-size: 10px; min-width: 55px;"
        )
        hdr.addWidget(self.lbl_health)
        layout.addLayout(hdr)

        # 2-column metrics grid: Label stacked on top of prominent large value for full scalability
        grid = QGridLayout()
        grid.setSpacing(2)
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(4)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        # Metric 1: Current
        lbl_cur_title = QLabel("CURRENT")
        lbl_cur_title.setStyleSheet("font-size: 9px; font-weight: 700; color: #718096; letter-spacing: 0.5px;")
        self.lbl_current = QLabel("0.00 A")
        self.lbl_current.setStyleSheet("font-size: 14px; font-weight: 800; color: #f7fafc; font-family: monospace;")
        grid.addWidget(lbl_cur_title, 0, 0)
        grid.addWidget(self.lbl_current, 1, 0)

        # Metric 2: Power
        lbl_pwr_title = QLabel("POWER")
        lbl_pwr_title.setStyleSheet("font-size: 9px; font-weight: 700; color: #718096; letter-spacing: 0.5px;")
        self.lbl_power = QLabel("0.0 W")
        self.lbl_power.setStyleSheet("font-size: 14px; font-weight: 800; color: #63b3ed; font-family: monospace;")
        grid.addWidget(lbl_pwr_title, 0, 1)
        grid.addWidget(self.lbl_power, 1, 1)

        # Metric 3: Temp
        lbl_tmp_title = QLabel("TEMPERATURE")
        lbl_tmp_title.setStyleSheet("font-size: 9px; font-weight: 700; color: #718096; letter-spacing: 0.5px;")
        self.lbl_temp = QLabel("25.0 °C")
        self.lbl_temp.setStyleSheet("font-size: 14px; font-weight: 800; color: #48bb78; font-family: monospace;")
        grid.addWidget(lbl_tmp_title, 2, 0)
        grid.addWidget(self.lbl_temp, 3, 0)

        # Metric 4: Torque
        lbl_trq_title = QLabel("TORQUE")
        lbl_trq_title.setStyleSheet("font-size: 9px; font-weight: 700; color: #718096; letter-spacing: 0.5px;")
        self.lbl_torque = QLabel("0.00 Nm")
        self.lbl_torque.setStyleSheet("font-size: 14px; font-weight: 800; color: #ecc94b; font-family: monospace;")
        grid.addWidget(lbl_trq_title, 2, 1)
        grid.addWidget(self.lbl_torque, 3, 1)

        layout.addLayout(grid)

        # Maintenance row
        maint_row = QHBoxLayout()
        maint_row.setContentsMargins(0, 2, 0, 0)
        lbl_maint_prefix = QLabel("MAINTENANCE:")
        lbl_maint_prefix.setStyleSheet("font-size: 9px; font-weight: 700; color: #718096; letter-spacing: 0.5px;")
        self.lbl_maint = QLabel("500 hrs remaining")
        self.lbl_maint.setStyleSheet("font-size: 11px; font-weight: 700; color: #a0aec0;")
        maint_row.addWidget(lbl_maint_prefix)
        maint_row.addWidget(self.lbl_maint)
        maint_row.addStretch()
        layout.addLayout(maint_row)

    def update_sample(self, s: MotorTelemetrySample) -> None:
        current_a = abs(s.current_ma) / 1000.0
        self.lbl_current.setText(f"{current_a:.2f} A")
        self.lbl_power.setText(f"{s.power_w:.1f} W")
        self.lbl_temp.setText(f"{s.temperature_c:.1f} °C")
        self.lbl_torque.setText(f"{s.estimated_torque_nm:.2f} Nm")
        maint_hours = max(50, 500 - int(s.lost_steps * 10))
        self.lbl_maint.setText(f"{maint_hours} hrs remaining")

    def set_compiled_health(self, status: MotorHealthStatus) -> None:
        """Synchronize the card health pill from the compiled Health & Diagnosis report."""
        self.lbl_health.setText(status.value)
        if status == MotorHealthStatus.PERFECT:
            self.lbl_health.setStyleSheet("background-color: #1c4532; color: #48bb78; font-weight: 800; border-radius: 4px; padding: 2px 8px; font-size: 10px; min-width: 55px;")
        elif status == MotorHealthStatus.GOOD:
            self.lbl_health.setStyleSheet("background-color: #22543d; color: #68d391; font-weight: 800; border-radius: 4px; padding: 2px 8px; font-size: 10px; min-width: 55px;")
        elif status == MotorHealthStatus.POOR:
            self.lbl_health.setStyleSheet("background-color: #744210; color: #f6ad55; font-weight: 800; border-radius: 4px; padding: 2px 8px; font-size: 10px; min-width: 55px;")
        else:
            self.lbl_health.setStyleSheet("background-color: #742a2a; color: #fc8181; font-weight: 800; border-radius: 4px; padding: 2px 8px; font-size: 10px; min-width: 55px;")


class MonitorMode(QWidget):
    """Monitor Mode page hosting 12-motor numbers and multi-timeline graphs."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links
        self.manager = TelemetryManager()
        self.db = self.manager.db

        # Seed historical database if empty so queries for last week/day immediately show realistic records
        self.db.seed_historical_samples_if_empty()

        # Load YAML configuration for graph limits & time windows
        self._load_monitoring_config()

        self.current_angles: Dict[str, List[float]] = {
            "arm_a": [0.0] * 6,
            "arm_b": [0.0] * 6,
        }

        # Rolling history buffers for 12 motors and total powers (600 points at 10 Hz = 60 seconds)
        # Each deque stores (timestamp, value) tuples
        self._history: Dict[str, Dict[Any, Any]] = {
            "arm_a": {
                "total_power": deque(maxlen=600),
                **{
                    j: {
                        "current": deque(maxlen=600),
                        "temperature": deque(maxlen=600),
                        "power": deque(maxlen=600),
                        "lost_steps": deque(maxlen=600),
                    }
                    for j in range(1, 7)
                },
            },
            "arm_b": {
                "total_power": deque(maxlen=600),
                **{
                    j: {
                        "current": deque(maxlen=600),
                        "temperature": deque(maxlen=600),
                        "power": deque(maxlen=600),
                        "lost_steps": deque(maxlen=600),
                    }
                    for j in range(1, 7)
                },
            },
        }

        self._last_db_query_time: float = 0.0
        self._last_queried_timeline: Optional[str] = None
        self._last_queried_info_type: Optional[str] = None

        # Seed initial realistic baseline data so UI starts with immediate numbers and 60-second curves
        self._seed_initial_telemetry()

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        self.sub_tabs = QTabWidget(self)
        self._build_numbers_tab()
        self._build_graphs_tab()
        layout.addWidget(self.sub_tabs)

        # Refresh timer (10 Hz)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh_live_data)
        self.timer.start(100)

    def _load_monitoring_config(self) -> None:
        """Loads voltage, Y-axis limits, and X-axis windows from ~/.config/robotarm/arms.yaml."""
        limits = load_monitoring_limits()
        self.voltage_v = float(limits["voltage_v"])
        self.y_lim_current = limits["y_lim_current"]  # type: ignore[assignment]
        self.y_lim_current_j2 = limits["y_lim_current_j2"]  # type: ignore[assignment]
        self.y_lim_temp = limits["y_lim_temp"]  # type: ignore[assignment]
        self.y_lim_power_motor = limits["y_lim_power_motor"]  # type: ignore[assignment]
        self.y_lim_power_j2 = limits["y_lim_power_j2"]  # type: ignore[assignment]
        self.y_lim_power_total = limits["y_lim_power_total"]  # type: ignore[assignment]
        self.y_lim_lost_steps = limits["y_lim_lost_steps"]  # type: ignore[assignment]

        try:
            cfg = StorageManager().load_config()
        except Exception:
            cfg = {}
        mon_cfg = cfg.get("monitoring", {})
        tw = mon_cfg.get("time_windows", {})
        self.time_windows_s = {
            "Last minute": float(tw.get("last_minute", 60)),
            "Last 10 minutes": float(tw.get("last_10_minutes", 600)),
            "Last hour": float(tw.get("last_hour", 3600)),
            "Last day": float(tw.get("last_day", 86400)),
            "Last week": float(tw.get("last_week", 604800)),
            "Last month": float(tw.get("last_month", 2592000)),
            "Last 3 months": float(tw.get("last_3_months", 7776000)),
            "Last 6 months": float(tw.get("last_6_months", 15552000)),
        }

    def _seed_initial_telemetry(self) -> None:
        """Initialize 60-second rolling history buffer from recent DB records or clean 0.0 baseline."""
        now = time.time()
        start_t = now - 60.0

        # Attempt to load genuine recent samples from database (if app was running within last 60s)
        has_recent = False
        try:
            with self.db._lock, self.db._get_connection() as conn:
                row = conn.execute(
                    "SELECT MAX(timestamp) FROM telemetry_raw WHERE timestamp >= ?",
                    (start_t,),
                ).fetchone()
                if row and row[0] is not None:
                    has_recent = True
        except Exception:
            has_recent = False

        if has_recent:
            for arm_name in ("arm_a", "arm_b"):
                for j_id in range(1, 7):
                    x_c, y_c = self.db.query_history_timeline(arm_name, start_t, now, joint_id=j_id, metric="current", max_points=60)
                    _, y_t = self.db.query_history_timeline(arm_name, start_t, now, joint_id=j_id, metric="temperature", max_points=60)
                    _, y_p = self.db.query_history_timeline(arm_name, start_t, now, joint_id=j_id, metric="power", max_points=60)
                    _, y_ls = self.db.query_history_timeline(arm_name, start_t, now, joint_id=j_id, metric="lost_steps", max_points=60)
                    for x, c, t, p, ls in zip(x_c, y_c, y_t, y_p, y_ls):
                        t_stamp = now + x
                        self._history[arm_name][j_id]["current"].append((t_stamp, c))
                        self._history[arm_name][j_id]["temperature"].append((t_stamp, t))
                        self._history[arm_name][j_id]["power"].append((t_stamp, p))
                        self._history[arm_name][j_id]["lost_steps"].append((t_stamp, ls))

                _, y_pwr = self.db.query_history_timeline(arm_name, start_t, now, joint_id=None, metric="power", max_points=60)
                if x_c:
                    for x, p in zip(x_c, y_pwr):
                        self._history[arm_name]["total_power"].append((now + x, p))
        else:
            # Clean baseline: robot is idle (0.0 A current, 0.0 W power, 25.0 °C ambient temp, 0 lost steps)
            for step in range(60):
                t_stamp = now - (60 - step) * 1.0
                for arm_name in ("arm_a", "arm_b"):
                    for j_id in range(1, 7):
                        self._history[arm_name][j_id]["current"].append((t_stamp, 0.0))
                        self._history[arm_name][j_id]["temperature"].append((t_stamp, 25.0))
                        self._history[arm_name][j_id]["power"].append((t_stamp, 0.0))
                        self._history[arm_name][j_id]["lost_steps"].append((t_stamp, 0.0))
                    self._history[arm_name]["total_power"].append((t_stamp, 0.0))

    # --------------------------------------------------------------------------
    # Sub-tab 1: Monitoring Numbers (Section 1.1)
    # --------------------------------------------------------------------------

    def _build_numbers_tab(self) -> None:
        from app.ui.theme import configure_scroll_area

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        configure_scroll_area(scroll)

        page = QWidget()
        page_layout = QHBoxLayout(page)
        page_layout.setContentsMargins(6, 6, 6, 6)
        page_layout.setSpacing(10)

        # Arm A Container
        grp_a = QGroupBox(f"Arm A — Telemetry ({self.voltage_v:.0f}V Supply)")
        layout_a = QVBoxLayout(grp_a)
        layout_a.setContentsMargins(8, 8, 8, 8)
        layout_a.setSpacing(6)
        self.lbl_power_a = QLabel("Total Arm Power: 0.0 W")
        self.lbl_power_a.setStyleSheet("font-size: 13px; font-weight: 800; color: #63b3ed; margin-bottom: 4px;")
        layout_a.addWidget(self.lbl_power_a)

        grid_a = QGridLayout()
        grid_a.setSpacing(8)
        self.motor_cards_a: List[MotorCardWidget] = []
        for i in range(1, 7):
            card = MotorCardWidget(i)
            self.motor_cards_a.append(card)
            grid_a.addWidget(card, (i - 1) // 2, (i - 1) % 2)
        layout_a.addLayout(grid_a)
        page_layout.addWidget(grp_a)

        # Arm B Container
        grp_b = QGroupBox(f"Arm B — Telemetry ({self.voltage_v:.0f}V Supply)")
        layout_b = QVBoxLayout(grp_b)
        layout_b.setContentsMargins(8, 8, 8, 8)
        layout_b.setSpacing(6)
        self.lbl_power_b = QLabel("Total Arm Power: 0.0 W")
        self.lbl_power_b.setStyleSheet("font-size: 13px; font-weight: 800; color: #63b3ed; margin-bottom: 4px;")
        layout_b.addWidget(self.lbl_power_b)

        grid_b = QGridLayout()
        grid_b.setSpacing(8)
        self.motor_cards_b: List[MotorCardWidget] = []
        for i in range(1, 7):
            card = MotorCardWidget(i)
            self.motor_cards_b.append(card)
            grid_b.addWidget(card, (i - 1) // 2, (i - 1) % 2)
        layout_b.addLayout(grid_b)
        page_layout.addWidget(grp_b)

        scroll.setWidget(page)
        self.sub_tabs.addTab(scroll, "Monitoring numbers")

    # --------------------------------------------------------------------------
    # Sub-tab 2: Monitoring Graphs (Section 1.2)
    # --------------------------------------------------------------------------

    def _build_graphs_tab(self) -> None:
        page = QWidget()
        page_layout = QVBoxLayout(page)
        page_layout.setContentsMargins(4, 4, 4, 4)
        page_layout.setSpacing(6)

        # Controls bar
        ctrl_bar = QHBoxLayout()
        ctrl_bar.addWidget(QLabel("Info Type:"))
        self.combo_info_type = QComboBox()
        self.combo_info_type.addItems(["Ampere", "Temperature", "Power", "Lost Steps"])
        self.combo_info_type.currentIndexChanged.connect(self._on_controls_changed)
        ctrl_bar.addWidget(self.combo_info_type)

        ctrl_bar.addSpacing(16)

        ctrl_bar.addWidget(QLabel("Timeline:"))
        self.combo_timeline = QComboBox()
        self.combo_timeline.addItems([
            "Last minute",
            "Last 10 minutes",
            "Last hour",
            "Last day",
            "Last week",
            "Last month",
            "Last 3 months",
            "Last 6 months",
            "Last program cycle",
        ])
        self.combo_timeline.setCurrentText("Last minute")
        self.combo_timeline.currentIndexChanged.connect(self._on_controls_changed)
        ctrl_bar.addWidget(self.combo_timeline)

        ctrl_bar.addSpacing(16)

        # Recording Toggle Button
        self.btn_toggle_recording = QPushButton("⏸ Pause Recording")
        self.btn_toggle_recording.setToolTip("Pause or resume recording telemetry data to history database")
        self.btn_toggle_recording.setStyleSheet(
            "QPushButton { background-color: #2b6cb0; color: #ebf8ff; border: 1px solid #3182ce; "
            "border-radius: 4px; padding: 4px 12px; font-weight: 700; font-size: 11px; } "
            "QPushButton:hover { background-color: #3182ce; }"
        )
        self.btn_toggle_recording.clicked.connect(self._on_toggle_recording_clicked)
        ctrl_bar.addWidget(self.btn_toggle_recording)

        ctrl_bar.addSpacing(8)

        # Clear History Database Button
        self.btn_clear_history = QPushButton("🗑 Clear History")
        self.btn_clear_history.setToolTip("Permanently delete all stored telemetry records and reset graph history")
        self.btn_clear_history.setStyleSheet(
            "QPushButton { background-color: #742a2a; color: #fff5f5; border: 1px solid #9b2c2c; "
            "border-radius: 4px; padding: 4px 12px; font-weight: 700; font-size: 11px; } "
            "QPushButton:hover { background-color: #9b2c2c; }"
        )
        self.btn_clear_history.clicked.connect(self._on_clear_history_clicked)
        ctrl_bar.addWidget(self.btn_clear_history)

        ctrl_bar.addStretch()
        page_layout.addLayout(ctrl_bar)

        # Scrollable area for 14 plots (6 motors + 1 total power per arm)
        from app.ui.theme import configure_scroll_area

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        configure_scroll_area(scroll, repaint_on_scroll=False)
        scroll.viewport().setAttribute(Qt.WA_OpaquePaintEvent)
        content = QWidget()
        content_layout = QHBoxLayout(content)
        content_layout.setSpacing(8)

        joint_names = [
            "J1: Base Yaw",
            "J2: Shoulder Pitch",
            "J3: Elbow Pitch",
            "J4: Wrist 1 Roll",
            "J5: Wrist 2 Pitch",
            "J6: Wrist 3 Roll",
        ]

        # Arm A Plots Column
        col_a = QVBoxLayout()
        col_a.addWidget(QLabel(f"<b>Arm A Motors ({self.voltage_v:.0f}V NEMA 17 / J2 NEMA 23)</b>"))
        self.plots_a: List[pg.PlotWidget] = []
        self.curves_a: List[any] = []
        for i in range(6):
            pw = pg.PlotWidget(title=f"Arm A — {joint_names[i]}")
            pw.setMinimumHeight(120)
            self._configure_plot_widget(pw)
            curve = pw.plot(pen=pg.mkPen(color="#38bdf8", width=2))
            self.plots_a.append(pw)
            self.curves_a.append(curve)
            col_a.addWidget(pw)

        # Total power plot A
        col_a.addWidget(QLabel("<b>Arm A Total Power</b>"))
        self.total_power_plot_a = pg.PlotWidget(title="Arm A Total Power (W)")
        self.total_power_plot_a.setMinimumHeight(220)
        self._configure_plot_widget(self.total_power_plot_a)
        self.curve_total_a = self.total_power_plot_a.plot(pen=pg.mkPen(color="#63b3ed", width=2))
        col_a.addWidget(self.total_power_plot_a)
        content_layout.addLayout(col_a)

        # Arm B Plots Column
        col_b = QVBoxLayout()
        col_b.addWidget(QLabel(f"<b>Arm B Motors ({self.voltage_v:.0f}V NEMA 17 / J2 NEMA 23)</b>"))
        self.plots_b: List[pg.PlotWidget] = []
        self.curves_b: List[any] = []
        for i in range(6):
            pw = pg.PlotWidget(title=f"Arm B — {joint_names[i]}")
            pw.setMinimumHeight(120)
            self._configure_plot_widget(pw)
            curve = pw.plot(pen=pg.mkPen(color="#fb923c", width=2))
            self.plots_b.append(pw)
            self.curves_b.append(curve)
            col_b.addWidget(pw)

        # Total power plot B
        col_b.addWidget(QLabel("<b>Arm B Total Power</b>"))
        self.total_power_plot_b = pg.PlotWidget(title="Arm B Total Power (W)")
        self.total_power_plot_b.setMinimumHeight(220)
        self._configure_plot_widget(self.total_power_plot_b)
        self.curve_total_b = self.total_power_plot_b.plot(pen=pg.mkPen(color="#f6ad55", width=2))
        col_b.addWidget(self.total_power_plot_b)
        content_layout.addLayout(col_b)

        scroll.setWidget(content)
        page_layout.addWidget(scroll)

        self.sub_tabs.addTab(page, "Monitoring graphs")

        # Apply initial fixed ranges
        self._apply_axes_limits()

    def _configure_plot_widget(self, pw: pg.PlotWidget) -> None:
        """Configures a PlotWidget with fixed axes, no auto-zoom bouncing, and no mouse drag."""
        pw.showGrid(x=True, y=True, alpha=0.3)
        pw.enableAutoRange(enable=False)
        pw.setMouseEnabled(x=False, y=False)
        pw.setMenuEnabled(False)
        pw.setAntialiasing(False)
        pw.setClipToView(True)
        pw.setDownsampling(auto=True, mode="peak")

    @Slot()
    def _on_controls_changed(self) -> None:
        """Handler for info type or timeline dropdown changes."""
        self._apply_axes_limits()
        self._last_db_query_time = 0.0
        self._update_graph_curves()

    @Slot()
    def _on_toggle_recording_clicked(self) -> None:
        """Toggles telemetry history recording state."""
        currently_enabled = self.manager.recording_enabled
        new_state = not currently_enabled
        self.manager.set_recording_enabled(new_state)

        if new_state:
            self.btn_toggle_recording.setText("⏸ Pause Recording")
            self.btn_toggle_recording.setStyleSheet(
                "QPushButton { background-color: #2b6cb0; color: #ebf8ff; border: 1px solid #3182ce; "
                "border-radius: 4px; padding: 4px 12px; font-weight: 700; font-size: 11px; } "
                "QPushButton:hover { background-color: #3182ce; }"
            )
        else:
            self.btn_toggle_recording.setText("▶ Resume Recording")
            self.btn_toggle_recording.setStyleSheet(
                "QPushButton { background-color: #744210; color: #feebc8; border: 1px solid #975a16; "
                "border-radius: 4px; padding: 4px 12px; font-weight: 700; font-size: 11px; } "
                "QPushButton:hover { background-color: #975a16; }"
            )

    @Slot()
    def _on_clear_history_clicked(self) -> None:
        """Confirms and permanently clears all stored telemetry database history."""
        reply = QMessageBox.question(
            self,
            "Reset Telemetry Database",
            "Are you sure you want to permanently delete all stored telemetry data?\n\n"
            "This will clear the database, erase uncommitted history, and reset all graphs to zero.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self.manager.clear_history()
            # Reset in-memory 60s ring buffer to zero baseline
            now = time.time()
            for arm_name in ("arm_a", "arm_b"):
                for j_id in range(1, 7):
                    self._history[arm_name][j_id]["current"].clear()
                    self._history[arm_name][j_id]["temperature"].clear()
                    self._history[arm_name][j_id]["power"].clear()
                    for step in range(60):
                        t_stamp = now - (60 - step) * 1.0
                        self._history[arm_name][j_id]["current"].append((t_stamp, 0.0))
                        self._history[arm_name][j_id]["temperature"].append((t_stamp, 25.0))
                        self._history[arm_name][j_id]["power"].append((t_stamp, 0.0))
                        self._history[arm_name][j_id]["lost_steps"].append((t_stamp, 0.0))
                self._history[arm_name]["total_power"].clear()
                for step in range(60):
                    self._history[arm_name]["total_power"].append((now - (60 - step) * 1.0, 0.0))

            self._last_db_query_time = 0.0
            # Clear all curves immediately
            for curve in self.curves_a + self.curves_b + [self.curve_total_a, self.curve_total_b]:
                curve.setData([], [])

            # Re-render current timeline
            self._update_graph_curves()

    def _apply_axes_limits(self) -> None:
        """Sets fixed Y and X axis limits from YAML configuration to prevent auto-zooming."""
        timeline = self.combo_timeline.currentText()
        info_type = self.combo_info_type.currentText().lower()

        if timeline == "Last program cycle":
            for pw in self.plots_a + self.plots_b + [self.total_power_plot_a, self.total_power_plot_b]:
                pw.setXRange(0.0, 100.0, padding=0.0)
                pw.setLabel("bottom", "Cycle Progress (%)")
            for pw in (self.total_power_plot_a, self.total_power_plot_b):
                pw.setYRange(self.y_lim_power_total[0], self.y_lim_power_total[1], padding=0.0)
                pw.setLabel("left", "Total Power (W)")
            return

        spec = TIMELINE_X_SPECS.get(timeline, {"divisor": 1.0, "x_min": -60.0, "label": "Time relative to now (s)"})
        x_min = spec["x_min"]
        x_max = 0.0
        bottom_label = spec["label"]

        if info_type == "ampere":
            y_label = "Current (A)"
        elif info_type == "temperature":
            y_label = "Temperature (°C)"
        elif info_type == "lost steps":
            y_label = "Lost Steps"
        else:  # power
            y_label = "Power (W)"

        # Set 12 motor plots limits (J2 uses TB6600 4500 mA / 108 W scaling)
        for plots in (self.plots_a, self.plots_b):
            for idx, pw in enumerate(plots):
                if info_type == "ampere":
                    y_min, y_max = self.y_lim_current_j2 if idx == 1 else self.y_lim_current
                elif info_type == "temperature":
                    y_min, y_max = self.y_lim_temp
                elif info_type == "lost steps":
                    y_min, y_max = self.y_lim_lost_steps
                else:
                    y_min, y_max = self.y_lim_power_j2 if idx == 1 else self.y_lim_power_motor
                pw.setXRange(x_min, x_max, padding=0.0)
                pw.setYRange(y_min, y_max, padding=0.0)
                pw.setLabel("bottom", bottom_label)
                pw.setLabel("left", y_label)

        # Set total power plots limits: ALWAYS 0 to 240 W and Total Power (W)
        tp_min, tp_max = self.y_lim_power_total
        for pw in (self.total_power_plot_a, self.total_power_plot_b):
            pw.setXRange(x_min, x_max, padding=0.0)
            pw.setYRange(tp_min, tp_max, padding=0.0)
            pw.setLabel("bottom", bottom_label)
            pw.setLabel("left", "Total Power (W)")

    def _is_real_arm(self, arm_name: str) -> bool:
        link = self.arm_links.get(arm_name)
        return link is not None and not isinstance(link, FakeArmLink)

    def on_telemetry(self, arm_name: str, response: any) -> None:
        """Slot for incoming telemetry updates from hardware or simulator."""
        now = time.time()
        if isinstance(response, EnvironmentResponse):
            currents = getattr(response, "currents_ma", [])
            temps = getattr(response, "temperatures_c", [])
            pwr_sum = 0.0
            is_real = self._is_real_arm(arm_name)

            for i in range(min(6, len(currents))):
                joint_id = i + 1
                if currents[i] is None:
                    continue
                c_ma = float(currents[i])
                t_c = float(temps[i]) if i < len(temps) and temps[i] is not None else 25.0
                curr_a = c_ma / 1000.0
                pwr_w = curr_a * self.voltage_v
                pwr_sum += pwr_w

                deg = self.current_angles[arm_name][i]
                self.manager.record_telemetry(
                    arm=arm_name,
                    joint_id=joint_id,
                    target_deg=deg,
                    actual_deg=deg,
                    current_ma=c_ma,
                    voltage_v=self.voltage_v,
                    temperature_c=t_c,
                    is_real=is_real,
                )

                hist = self._history[arm_name][joint_id]
                hist["current"].append((now, curr_a))
                hist["temperature"].append((now, t_c))
                hist["power"].append((now, pwr_w))

            self._history[arm_name]["total_power"].append((now, pwr_sum))

        elif isinstance(response, LostStepsResponse):
            deltas = self.manager.ingest_lost_steps(arm_name, response.lost_steps)
            for idx in range(min(6, len(deltas))):
                joint_id = idx + 1
                self._history[arm_name][joint_id]["lost_steps"].append((now, float(deltas[idx])))

        elif isinstance(response, PositionResponse):
            angles = response.encoder_angles_deg or response.stepper_angles_deg
            if angles:
                prev = self.current_angles[arm_name]
                self.current_angles[arm_name] = [
                    float(angles[i]) if i < len(angles) and angles[i] is not None else prev[i]
                    for i in range(6)
                ]

    def apply_compiled_health(self, report: Optional[SystemDiagnosisReport]) -> None:
        """Apply compiled joint health statuses uniformly to all 12 MotorCards."""
        if report is None:
            return
        for idx, card in enumerate(self.motor_cards_a):
            jr = report.joints.get(("arm_a", idx + 1))
            if jr is not None:
                card.set_compiled_health(jr.health_state)
        for idx, card in enumerate(self.motor_cards_b):
            jr = report.joints.get(("arm_b", idx + 1))
            if jr is not None:
                card.set_compiled_health(jr.health_state)

    @Slot()
    def _refresh_live_data(self) -> None:
        """Poll telemetry and refresh number cards and graphs."""
        power_a = 0.0
        for i in range(1, 7):
            sample = self.manager.get_latest_sample("arm_a", i)
            if sample:
                self.motor_cards_a[i - 1].update_sample(sample)
                power_a += sample.power_w
        self.lbl_power_a.setText(f"Total Arm Power: {power_a:.1f} W")

        power_b = 0.0
        for i in range(1, 7):
            sample = self.manager.get_latest_sample("arm_b", i)
            if sample:
                self.motor_cards_b[i - 1].update_sample(sample)
                power_b += sample.power_w
        self.lbl_power_b.setText(f"Total Arm Power: {power_b:.1f} W")

        if self.sub_tabs.currentIndex() == 1:
            self._update_graph_curves()

    @Slot()
    def _update_graph_curves(self) -> None:
        """Render multi-timeline or live streaming graph plots."""
        now = time.time()
        timeline = self.combo_timeline.currentText()
        info_type = self.combo_info_type.currentText().lower()

        if timeline == "Last program cycle":
            self._render_cycle_overlay(info_type)
            return

        # Map metric selection
        if info_type == "ampere":
            key = "current"
            unit = "A"
        elif info_type == "temperature":
            key = "temperature"
            unit = "°C"
        elif info_type == "lost steps":
            key = "lost_steps"
            unit = "steps"
        else:
            key = "power"
            unit = "W"

        joint_names = [
            "J1: Base Yaw",
            "J2: Shoulder Pitch",
            "J3: Elbow Pitch",
            "J4: Wrist 1 Roll",
            "J5: Wrist 2 Pitch",
            "J6: Wrist 3 Roll",
        ]

        if timeline == "Last minute":
            # Live 60-second window (-60s to 0s)
            for i, curve in enumerate(self.curves_a):
                joint_id = i + 1
                pts = list(self._history["arm_a"][joint_id][key])
                if pts:
                    x_vals = [t - now for t, v in pts]
                    y_vals = [v for t, v in pts]
                    curve.setData(x_vals, y_vals)
                else:
                    curve.setData([], [])

            for i, curve in enumerate(self.curves_b):
                joint_id = i + 1
                pts = list(self._history["arm_b"][joint_id][key])
                if pts:
                    x_vals = [t - now for t, v in pts]
                    y_vals = [v for t, v in pts]
                    curve.setData(x_vals, y_vals)
                else:
                    curve.setData([], [])

            pwr_a = list(self._history["arm_a"]["total_power"])
            if pwr_a:
                x_vals = [t - now for t, v in pwr_a]
                y_vals = [v for t, v in pwr_a]
                self.curve_total_a.setData(x_vals, y_vals)
            else:
                self.curve_total_a.setData([], [])

            pwr_b = list(self._history["arm_b"]["total_power"])
            if pwr_b:
                x_vals = [t - now for t, v in pwr_b]
                y_vals = [v for t, v in pwr_b]
                self.curve_total_b.setData(x_vals, y_vals)
            else:
                self.curve_total_b.setData([], [])

        else:
            # Historical timeline queries from SQLite history.db (e.g. Last week, Last day, etc.)
            # Query once upon timeline/metric change, and thereafter once per flush interval (300s)
            flush_interval = getattr(self.manager, "flush_interval_seconds", 300.0)
            is_new_selection = (
                timeline != getattr(self, "_last_queried_timeline", None) or
                info_type != getattr(self, "_last_queried_info_type", None)
            )

            if not is_new_selection and (now - self._last_db_query_time < flush_interval):
                return

            self._last_db_query_time = now
            self._last_queried_timeline = timeline
            self._last_queried_info_type = info_type

            window_s = self.time_windows_s.get(timeline, 600.0)
            start_t = now - window_s

            spec = TIMELINE_X_SPECS.get(timeline, {"divisor": 1.0})
            divisor = spec["divisor"]

            for i, curve in enumerate(self.curves_a):
                joint_id = i + 1
                x_vals, y_vals = self.manager.query_timeline("arm_a", start_t, now, joint_id=joint_id, metric=key)
                if x_vals:
                    scaled_x = [x / divisor for x in x_vals]
                    curve.setData(scaled_x, y_vals)
                else:
                    curve.setData([], [])

            for i, curve in enumerate(self.curves_b):
                joint_id = i + 1
                x_vals, y_vals = self.manager.query_timeline("arm_b", start_t, now, joint_id=joint_id, metric=key)
                if x_vals:
                    scaled_x = [x / divisor for x in x_vals]
                    curve.setData(scaled_x, y_vals)
                else:
                    curve.setData([], [])

            # Total Power queries (always scaled to divisor)
            x_a, y_a = self.manager.query_timeline("arm_a", start_t, now, joint_id=None, metric="power")
            if x_a:
                scaled_x_a = [x / divisor for x in x_a]
                self.curve_total_a.setData(scaled_x_a, y_a)
            else:
                self.curve_total_a.setData([], [])

            x_b, y_b = self.manager.query_timeline("arm_b", start_t, now, joint_id=None, metric="power")
            if x_b:
                scaled_x_b = [x / divisor for x in x_b]
                self.curve_total_b.setData(scaled_x_b, y_b)
            else:
                self.curve_total_b.setData([], [])

    def _render_cycle_overlay(self, metric: str) -> None:
        """Render 3 overlaid cycles: Current (full), Prev (medium), Cycle -2 (dim)."""
        alphas = [255, 120, 50]  # Full, medium, dim

        for arm_name, plots in [("arm_a", self.plots_a), ("arm_b", self.plots_b)]:
            for i, pw in enumerate(plots):
                joint_id = i + 1
                pw.clear()
                overlays = self.db.get_cycle_overlay(arm_name, joint_id=joint_id, max_cycles=3)
                for c_idx, overlay in enumerate(overlays[:3]):
                    samples = overlay.samples
                    if samples:
                        if metric == "ampere":
                            y_vals = [abs(s.current_ma) / 1000.0 for s in samples]
                        elif metric == "temperature":
                            y_vals = [s.temperature_c for s in samples]
                        else:  # power (12V)
                            y_vals = [(abs(s.current_ma) / 1000.0) * self.voltage_v for s in samples]

                        x_vals = [s.progress_pct for s in samples]
                        pen = pg.mkPen(color=(72, 187, 120, alphas[c_idx]), width=2 if c_idx == 0 else 1)
                        pw.plot(x_vals, y_vals, pen=pen)

        # Overlays for Total Power plots
        for arm_name, pw_tp in [("arm_a", self.total_power_plot_a), ("arm_b", self.total_power_plot_b)]:
            pw_tp.clear()
            overlays = self.db.get_cycle_overlay(arm_name, joint_id=None, max_cycles=3)
            for c_idx, overlay in enumerate(overlays[:3]):
                samples = overlay.samples
                if samples:
                    y_vals = [(abs(s.current_ma) / 1000.0) * self.voltage_v for s in samples]
                    x_vals = [s.progress_pct for s in samples]
                    color = (99, 179, 237, alphas[c_idx]) if arm_name == "arm_a" else (246, 173, 85, alphas[c_idx])
                    pen = pg.mkPen(color=color, width=2 if c_idx == 0 else 1)
                    pw_tp.plot(x_vals, y_vals, pen=pen)

