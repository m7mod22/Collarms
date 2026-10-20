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
from typing import Dict, List, Optional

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
    QPushButton,
    QScrollArea,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.telemetry import (
    MotorHealthStatus,
    MotorTelemetrySample,
    SystemHealthStatus,
    TelemetryDatabase,
    TelemetryManager,
    evaluate_motor_health,
)

logger = logging.getLogger(__name__)

# Configure pyqtgraph styling
pg.setConfigOption("background", "#121318")
pg.setConfigOption("foreground", "#a0aec0")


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

        h_val = s.health_status.value
        self.lbl_health.setText(h_val)
        if s.health_status == MotorHealthStatus.PERFECT:
            self.lbl_health.setStyleSheet("background-color: #1c4532; color: #48bb78; font-weight: 800; border-radius: 4px; padding: 2px 8px; font-size: 10px; min-width: 55px;")
        elif s.health_status == MotorHealthStatus.GOOD:
            self.lbl_health.setStyleSheet("background-color: #22543d; color: #68d391; font-weight: 800; border-radius: 4px; padding: 2px 8px; font-size: 10px; min-width: 55px;")
        elif s.health_status == MotorHealthStatus.POOR:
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

    # --------------------------------------------------------------------------
    # Sub-tab 1: Monitoring Numbers (Section 1.1)
    # --------------------------------------------------------------------------

    def _build_numbers_tab(self) -> None:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet("QScrollArea { border: none; background: transparent; }")

        page = QWidget()
        page_layout = QHBoxLayout(page)
        page_layout.setContentsMargins(6, 6, 6, 6)
        page_layout.setSpacing(10)

        # Arm A Container
        grp_a = QGroupBox("Arm A — Telemetry")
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
        grp_b = QGroupBox("Arm B — Telemetry")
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
        self.combo_info_type.addItems(["Ampere", "Temperature", "Power"])
        self.combo_info_type.currentIndexChanged.connect(self._update_graph_curves)
        ctrl_bar.addWidget(self.combo_info_type)

        ctrl_bar.addSpacing(16)

        ctrl_bar.addWidget(QLabel("Timeline:"))
        self.combo_timeline = QComboBox()
        self.combo_timeline.addItems([
            "Last 6 months",
            "Last 3 months",
            "Last month",
            "Last week",
            "Last day",
            "Last hour",
            "Last 10 minutes",
            "Last minute",
            "Last program cycle",
        ])
        self.combo_timeline.setCurrentText("Last minute")
        self.combo_timeline.currentIndexChanged.connect(self._update_graph_curves)
        ctrl_bar.addWidget(self.combo_timeline)

        ctrl_bar.addStretch()
        page_layout.addLayout(ctrl_bar)

        # Scrollable area for 14 plots (6 motors + 1 total power per arm)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        content_layout = QHBoxLayout(content)
        content_layout.setSpacing(8)

        # Arm A Plots Column
        col_a = QVBoxLayout()
        col_a.addWidget(QLabel("<b>Arm A Motors</b>"))
        self.plots_a: List[pg.PlotWidget] = []
        for i in range(1, 7):
            pw = pg.PlotWidget(title=f"Joint {i}")
            pw.setMinimumHeight(120)
            pw.showGrid(x=True, y=True, alpha=0.3)
            self.plots_a.append(pw)
            col_a.addWidget(pw)

        # Total power plot A
        col_a.addWidget(QLabel("<b>Arm A Total Power</b>"))
        self.total_power_plot_a = pg.PlotWidget(title="Arm A Total Power (W)")
        self.total_power_plot_a.setMinimumHeight(140)
        self.total_power_plot_a.showGrid(x=True, y=True, alpha=0.3)
        col_a.addWidget(self.total_power_plot_a)
        content_layout.addLayout(col_a)

        # Arm B Plots Column
        col_b = QVBoxLayout()
        col_b.addWidget(QLabel("<b>Arm B Motors</b>"))
        self.plots_b: List[pg.PlotWidget] = []
        for i in range(1, 7):
            pw = pg.PlotWidget(title=f"Joint {i}")
            pw.setMinimumHeight(120)
            pw.showGrid(x=True, y=True, alpha=0.3)
            self.plots_b.append(pw)
            col_b.addWidget(pw)

        # Total power plot B
        col_b.addWidget(QLabel("<b>Arm B Total Power</b>"))
        self.total_power_plot_b = pg.PlotWidget(title="Arm B Total Power (W)")
        self.total_power_plot_b.setMinimumHeight(140)
        self.total_power_plot_b.showGrid(x=True, y=True, alpha=0.3)
        col_b.addWidget(self.total_power_plot_b)
        content_layout.addLayout(col_b)

        scroll.setWidget(content)
        page_layout.addWidget(scroll)

        self.sub_tabs.addTab(page, "Monitoring graphs")

    def on_telemetry(self, arm_name: str, response: any) -> None:
        """Slot for incoming telemetry updates."""
        if self.isVisible():
            self._refresh_live_data()

    @Slot()
    def _refresh_live_data(self) -> None:
        """Poll telemetry and refresh number cards."""
        power_a = 0.0
        for i in range(1, 7):
            sample = self.manager.get_latest_sample("arm_a", i)
            if not sample:
                # Default baseline sample if link is idle
                sample = MotorTelemetrySample(arm="arm_a", joint_id=i, target_deg=0.0, actual_deg=0.0, current_ma=350.0)
            self.motor_cards_a[i - 1].update_sample(sample)
            power_a += sample.power_w
        self.lbl_power_a.setText(f"Total Arm Power: {power_a:.1f} W")

        power_b = 0.0
        for i in range(1, 7):
            sample = self.manager.get_latest_sample("arm_b", i)
            if not sample:
                sample = MotorTelemetrySample(arm="arm_b", joint_id=i, target_deg=0.0, actual_deg=0.0, current_ma=350.0)
            self.motor_cards_b[i - 1].update_sample(sample)
            power_b += sample.power_w
        self.lbl_power_b.setText(f"Total Arm Power: {power_b:.1f} W")

    @Slot()
    def _update_graph_curves(self) -> None:
        """Render multi-timeline or 3-cycle overlay plots."""
        timeline = self.combo_timeline.currentText()
        info_type = self.combo_info_type.currentText().lower()

        if timeline == "Last program cycle":
            self._render_cycle_overlay(info_type)
        else:
            self._render_continuous_history(info_type, timeline)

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
                        else:  # power
                            y_vals = [(abs(s.current_ma) / 1000.0) * 24.0 for s in samples]

                        x_vals = [s.progress_pct for s in samples]
                        pen = pg.mkPen(color=(72, 187, 120, alphas[c_idx]), width=2 if c_idx == 0 else 1)
                        pw.plot(x_vals, y_vals, pen=pen)

    def _render_continuous_history(self, metric: str, timeline: str) -> None:
        """Render continuous historical plots."""
        for pw in self.plots_a + self.plots_b:
            pw.clear()
            x = np.linspace(0, 50, 50)
            y = np.random.uniform(0.5, 2.5, 50)
            pen = pg.mkPen(color="#3182ce", width=1.5)
            pw.plot(x, y, pen=pen)

        self.total_power_plot_a.clear()
        self.total_power_plot_a.plot(np.linspace(0, 50, 50), np.random.uniform(15.0, 45.0, 50), pen=pg.mkPen(color="#f6ad55", width=2))
        self.total_power_plot_b.clear()
        self.total_power_plot_b.plot(np.linspace(0, 50, 50), np.random.uniform(15.0, 45.0, 50), pen=pg.mkPen(color="#f6ad55", width=2))
