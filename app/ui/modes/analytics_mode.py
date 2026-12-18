"""Mode 5: Analytics and Diagnosis Mode.

Implements:
- Rebuilt "Health & Diagnosis" sub-tab with 12-motor datasheet + trend cards:
  - Per-joint Motor Datasheet Health State (PERFECT, GOOD, POOR, FAULTY)
  - Per-joint Motor Condition Trend (HEALTHIER, STABLE, DEGRADING, EXTREMELY DEGRADING)
  - Plain-English explanation ("Why") comparing early vs. recent averages
  - Period selector: 1 Day (1h vs 1h), 1 Week / 1 Month / 3 Months / 6 Months (day vs day)
  - Compile cadence: startup, every 1 hour, manual "Compile Now", and shutdown
- "Historical Graphs" sub-tab (`HistoricalGraphsPanel`)
"""

from __future__ import annotations

import logging
from datetime import datetime
from typing import Dict, List, Optional, Tuple

from PySide6.QtCore import Qt, QTimer, Signal, Slot
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.storage import StorageManager
from app.core.telemetry import (
    DEFAULT_MOTOR_DATASHEETS,
    DIAGNOSIS_PERIOD_SPECS,
    JointDiagnosisReport,
    MotorConditionTrend,
    MotorHealthStatus,
    SystemDiagnosisReport,
    SystemHealthStatus,
    TelemetryManager,
)
from app.ui.widgets.historical_graphs_panel import HistoricalGraphsPanel

logger = logging.getLogger(__name__)


HEALTH_COLORS: Dict[MotorHealthStatus, Tuple[str, str, str]] = {
    MotorHealthStatus.PERFECT: ("#1c4532", "#48bb78", "#2f855a"),
    MotorHealthStatus.GOOD: ("#22543d", "#68d391", "#38a169"),
    MotorHealthStatus.POOR: ("#744210", "#ecc94b", "#d69e2e"),
    MotorHealthStatus.FAULTY: ("#742a2a", "#f56565", "#e53e3e"),
}

TREND_COLORS: Dict[MotorConditionTrend, Tuple[str, str, str]] = {
    MotorConditionTrend.HEALTHIER: ("#1d4044", "#4fd1c5", "#319795"),
    MotorConditionTrend.STABLE: ("#2a4365", "#90cdf4", "#3182ce"),
    MotorConditionTrend.DEGRADING: ("#744210", "#f6ad55", "#dd6b20"),
    MotorConditionTrend.EXTREMELY_DEGRADING: ("#742a2a", "#fc8181", "#e53e3e"),
}

SYSTEM_COLORS: Dict[SystemHealthStatus, Tuple[str, str, str]] = {
    SystemHealthStatus.OPTIMAL: ("#1c4532", "#48bb78", "#2f855a"),
    SystemHealthStatus.OPERATIONAL: ("#22543d", "#68d391", "#38a169"),
    SystemHealthStatus.WARNING: ("#744210", "#ecc94b", "#d69e2e"),
    SystemHealthStatus.CRITICAL: ("#742a2a", "#f56565", "#e53e3e"),
}


class JointDiagnosisCard(QFrame):
    """Compiled datasheet health state + temporal trend card for a single motor joint."""

    def __init__(self, arm_name: str, joint_id: int, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.arm_name = arm_name
        self.joint_id = joint_id
        self.setObjectName("diagnosisCard")
        self.setStyleSheet(
            "QFrame#diagnosisCard { background-color: #1a202c; border: 1px solid #2d3748; "
            "border-radius: 6px; padding: 8px; }"
        )
        self.setMinimumWidth(280)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(5)

        # Row 1: Joint + Datasheet Model + Health State pill
        hdr = QHBoxLayout()
        arm_lbl = "Arm A" if arm_name == "arm_a" else "Arm B"
        default_model = DEFAULT_MOTOR_DATASHEETS.get(joint_id, DEFAULT_MOTOR_DATASHEETS[1]).model
        self.lbl_title = QLabel(f"{arm_lbl} — Joint {joint_id}")
        self.lbl_title.setStyleSheet("font-weight: 800; color: #e2e8f0; font-size: 12px;")
        hdr.addWidget(self.lbl_title)

        self.lbl_model = QLabel(default_model)
        self.lbl_model.setStyleSheet("color: #94a3b8; font-size: 11px; font-weight: 600;")
        hdr.addWidget(self.lbl_model)
        hdr.addStretch()

        self.lbl_health = QLabel("PERFECT")
        self.lbl_health.setAlignment(Qt.AlignCenter)
        self.lbl_health.setStyleSheet(
            "background-color: #1c4532; color: #48bb78; border: 1px solid #2f855a; "
            "border-radius: 4px; padding: 2px 8px; font-weight: 800; font-size: 10px;"
        )
        hdr.addWidget(self.lbl_health)
        layout.addLayout(hdr)

        # Row 2: Motor Condition Trend under Health State
        trend_row = QHBoxLayout()
        lbl_cond_prefix = QLabel("Motor Condition:")
        lbl_cond_prefix.setStyleSheet("color: #a0aec0; font-size: 11px; font-weight: 600;")
        trend_row.addWidget(lbl_cond_prefix)

        self.lbl_condition = QLabel("STABLE")
        self.lbl_condition.setAlignment(Qt.AlignCenter)
        self.lbl_condition.setStyleSheet(
            "background-color: #2a4365; color: #90cdf4; border: 1px solid #3182ce; "
            "border-radius: 4px; padding: 2px 8px; font-weight: 800; font-size: 10px;"
        )
        trend_row.addWidget(self.lbl_condition)
        trend_row.addStretch()
        layout.addLayout(trend_row)

        # Row 3: Plain-English Why
        self.lbl_why = QLabel("Why: Waiting for compilation...")
        self.lbl_why.setWordWrap(True)
        self.lbl_why.setStyleSheet("color: #cbd5e0; font-size: 11px;")
        layout.addWidget(self.lbl_why)

        # Row 4: Baseline -> Recent comparison strip
        self.lbl_metrics = QLabel("Temp: -- | Current: -- | Lost Steps: --")
        self.lbl_metrics.setStyleSheet("color: #718096; font-size: 10px;")
        layout.addWidget(self.lbl_metrics)

    def apply_report(self, report: JointDiagnosisReport) -> None:
        self.lbl_model.setText(report.motor_model)

        self.lbl_health.setText(report.health_state.value)
        bg, fg, bd = HEALTH_COLORS.get(report.health_state, ("#1c4532", "#48bb78", "#2f855a"))
        self.lbl_health.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border: 1px solid {bd}; "
            f"border-radius: 4px; padding: 2px 8px; font-weight: 800; font-size: 10px;"
        )

        self.lbl_condition.setText(report.condition_trend.value)
        t_bg, t_fg, t_bd = TREND_COLORS.get(report.condition_trend, ("#2a4365", "#90cdf4", "#3182ce"))
        self.lbl_condition.setStyleSheet(
            f"background-color: {t_bg}; color: {t_fg}; border: 1px solid {t_bd}; "
            f"border-radius: 4px; padding: 2px 8px; font-weight: 800; font-size: 10px;"
        )

        self.lbl_why.setText(f"Why: {report.why}")
        if report.sample_count > 0:
            self.lbl_metrics.setText(
                f"Temp: {report.baseline_temp_c:.1f} -> {report.recent_temp_c:.1f}°C  |  "
                f"Current: {report.baseline_current_ma:.0f} -> {report.recent_current_ma:.0f} mA  |  "
                f"Lost: {report.baseline_lost_steps_hr:.1f} -> {report.recent_lost_steps_hr:.1f}/hr"
            )
        else:
            self.lbl_metrics.setText("No real-operation samples in period (simulation ignored)")


class AnalyticsMode(QWidget):
    """Analytics & Diagnosis workspace: compiled health trends + historical replay."""

    diagnosis_compiled = Signal(object)

    HOURLY_COMPILE_INTERVAL_MS = 3_600_000  # 1 hour

    def __init__(
        self,
        gate: Optional[CommandGate] = None,
        arm_links: Optional[Dict[str, BaseArmLink]] = None,
        telemetry_manager: Optional[TelemetryManager] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links or {}
        self._owns_manager = telemetry_manager is None
        self.telemetry_manager = telemetry_manager if telemetry_manager is not None else TelemetryManager()
        self.storage = StorageManager()
        self.latest_report: Optional[SystemDiagnosisReport] = None

        self._build_ui()

        # Compile immediately on startup so toolbar badges, Monitor cards, and Diagnosis agree
        self.compile_now()

        # Low-overhead 1-hour periodic compilation timer
        self.hourly_timer = QTimer(self)
        self.hourly_timer.setInterval(self.HOURLY_COMPILE_INTERVAL_MS)
        self.hourly_timer.timeout.connect(self.compile_now)
        self.hourly_timer.start()

    def _build_ui(self) -> None:
        root_layout = QVBoxLayout(self)
        root_layout.setContentsMargins(4, 4, 4, 4)

        self.sub_tabs = QTabWidget(self)
        root_layout.addWidget(self.sub_tabs)

        from app.ui.theme import configure_scroll_area

        self.scroll_area = QScrollArea(self)
        self.scroll_area.setWidgetResizable(True)
        configure_scroll_area(self.scroll_area)

        scroll_content = QWidget()
        scroll_content.setMinimumWidth(850)
        main_layout = QVBoxLayout(scroll_content)
        main_layout.setContentsMargins(8, 8, 8, 8)
        main_layout.setSpacing(8)

        # 1. Header Control & Overall Health Summary Card
        card_system = QFrame()
        card_system.setStyleSheet(
            "background-color: #1a202c; border: 1px solid #2d3748; border-radius: 8px; padding: 8px;"
        )
        l_sys = QHBoxLayout(card_system)
        l_sys.setContentsMargins(8, 6, 8, 6)
        l_sys.setSpacing(12)

        col_badge = QVBoxLayout()
        row_b = QHBoxLayout()
        lbl_prefix = QLabel("Overall System Health:")
        lbl_prefix.setStyleSheet("font-size: 13px; font-weight: 700; color: #a0aec0;")
        row_b.addWidget(lbl_prefix)

        self.lbl_sys_status = QLabel("OPTIMAL")
        self.lbl_sys_status.setStyleSheet(
            "background-color: #1c4532; color: #48bb78; border: 1px solid #2f855a; "
            "border-radius: 6px; padding: 4px 10px; font-weight: 800; font-size: 12px;"
        )
        row_b.addWidget(self.lbl_sys_status)
        row_b.addStretch()
        col_badge.addLayout(row_b)

        self.lbl_sys_message = QLabel("All 12 joints operating in optimal condition")
        self.lbl_sys_message.setStyleSheet("color: #cbd5e0; font-size: 11px;")
        col_badge.addWidget(self.lbl_sys_message)
        l_sys.addLayout(col_badge, stretch=2)

        # Right side: Period selector + Compile Now + Last Compiled timestamp
        controls_col = QVBoxLayout()
        controls_row = QHBoxLayout()
        controls_row.setSpacing(8)

        lbl_period = QLabel("Analysis Period:")
        lbl_period.setStyleSheet("color: #cbd5e0; font-weight: 700; font-size: 11px;")
        controls_row.addWidget(lbl_period)

        self.combo_period = QComboBox()
        for key, (label, _, _) in DIAGNOSIS_PERIOD_SPECS.items():
            self.combo_period.addItem(label, userData=key)
        self.combo_period.currentIndexChanged.connect(self._on_period_changed)
        controls_row.addWidget(self.combo_period)

        self.btn_compile_now = QPushButton("Compile Now")
        self.btn_compile_now.setToolTip(
            "Run motor health & datasheet trend compilation right now (otherwise runs at startup, every 1 hour, and shutdown)"
        )
        self.btn_compile_now.setStyleSheet(
            "QPushButton { background-color: #2b6cb0; color: #ebf8ff; border: 1px solid #3182ce; "
            "border-radius: 4px; padding: 5px 14px; font-weight: 700; font-size: 11px; } "
            "QPushButton:hover { background-color: #3182ce; }"
        )
        self.btn_compile_now.clicked.connect(self.compile_now)
        controls_row.addWidget(self.btn_compile_now)

        controls_col.addLayout(controls_row)

        self.lbl_last_compiled = QLabel("Last Compiled: --")
        self.lbl_last_compiled.setAlignment(Qt.AlignRight)
        self.lbl_last_compiled.setStyleSheet("color: #94a3b8; font-size: 11px;")
        controls_col.addWidget(self.lbl_last_compiled)

        l_sys.addLayout(controls_col, stretch=2)
        main_layout.addWidget(card_system)

        # 2. 12-Joint Diagnosis Matrix (Arm A & Arm B)
        matrix_widget = QWidget()
        matrix_layout = QHBoxLayout(matrix_widget)
        matrix_layout.setContentsMargins(0, 0, 0, 0)
        matrix_layout.setSpacing(10)

        grp_a = QGroupBox("Arm A — 6-Joint Datasheet & Trend Diagnosis")
        layout_cards_a = QVBoxLayout(grp_a)
        layout_cards_a.setSpacing(6)
        self.cards_a: List[JointDiagnosisCard] = []
        for i in range(1, 7):
            card = JointDiagnosisCard("arm_a", i, self)
            self.cards_a.append(card)
            layout_cards_a.addWidget(card)
        layout_cards_a.addStretch()
        matrix_layout.addWidget(grp_a)

        grp_b = QGroupBox("Arm B — 6-Joint Datasheet & Trend Diagnosis")
        layout_cards_b = QVBoxLayout(grp_b)
        layout_cards_b.setSpacing(6)
        self.cards_b: List[JointDiagnosisCard] = []
        for i in range(1, 7):
            card = JointDiagnosisCard("arm_b", i, self)
            self.cards_b.append(card)
            layout_cards_b.addWidget(card)
        layout_cards_b.addStretch()
        matrix_layout.addWidget(grp_b)

        main_layout.addWidget(matrix_widget, stretch=1)

        self.scroll_area.setWidget(scroll_content)
        self.sub_tabs.addTab(self.scroll_area, "Health & Diagnosis")

        self.historical_graphs_panel = HistoricalGraphsPanel(
            telemetry_manager=self.telemetry_manager,
            parent=self,
        )
        self.sub_tabs.addTab(self.historical_graphs_panel, "Historical Graphs")

    def selected_period_key(self) -> str:
        data = self.combo_period.currentData()
        return str(data) if data else "1d"

    @Slot()
    def _on_period_changed(self) -> None:
        self.compile_now()

    @Slot()
    def compile_now(self) -> SystemDiagnosisReport:
        """Compile all 12 joints against datasheet limits and historical period averages."""
        period_key = self.selected_period_key()
        report = self.telemetry_manager.compile_health_diagnosis(period_key=period_key)
        self.latest_report = report
        self._apply_report(report)
        self.diagnosis_compiled.emit(report)
        return report

    def _apply_report(self, report: SystemDiagnosisReport) -> None:
        bg, fg, bd = SYSTEM_COLORS.get(report.overall_status, ("#1c4532", "#48bb78", "#2f855a"))
        self.lbl_sys_status.setText(report.overall_status.value)
        self.lbl_sys_status.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border: 1px solid {bd}; "
            f"border-radius: 6px; padding: 4px 10px; font-weight: 800; font-size: 12px;"
        )
        self.lbl_sys_message.setText(report.overall_reason)
        ts_str = datetime.fromtimestamp(report.compiled_at).strftime("%Y-%m-%d %H:%M:%S")
        self.lbl_last_compiled.setText(f"Last Compiled: {ts_str}")

        for i, card in enumerate(self.cards_a):
            jr = report.joints.get(("arm_a", i + 1))
            if jr is not None:
                card.apply_report(jr)
        for i, card in enumerate(self.cards_b):
            jr = report.joints.get(("arm_b", i + 1))
            if jr is not None:
                card.apply_report(jr)

    def on_telemetry(self, arm_name: str, response: object) -> None:
        """Intentional no-op: diagnosis compiles at startup, hourly, manual click, and shutdown."""
        return None

    def cleanup(self) -> None:
        """Compile final shutdown health snapshot, stop timers, and release owned manager."""
        if hasattr(self, "hourly_timer"):
            self.hourly_timer.stop()
        try:
            self.compile_now()
        except Exception as exc:
            logger.warning(f"Shutdown health diagnosis compilation failed: {exc}")
        if hasattr(self, "historical_graphs_panel"):
            self.historical_graphs_panel.cleanup()
        if self._owns_manager and hasattr(self, "telemetry_manager") and self.telemetry_manager is not None:
            self.telemetry_manager.stop()
