"""Historical Graphs & Past Timestamp Replay Widget.

Dedicated replay view inside Analytics and Diagnosis that reads historical
telemetry from the shared TelemetryManager/SQLite database without disturbing
the live Monitoring graphs or background recording threads.
"""

from __future__ import annotations

import logging
import time
from datetime import datetime
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QDateTime, QTimer, Qt, Slot
from PySide6.QtWidgets import (
    QComboBox,
    QDateTimeEdit,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from app.core.storage import TeleopOperationRecord, load_teleop_operations
from app.core.telemetry import TelemetryManager, load_monitoring_limits
from app.ui.theme import DARK_BUTTON_BG, DARK_PANEL_BG, configure_scroll_area

logger = logging.getLogger(__name__)

WINDOW_OPTIONS: Dict[str, Tuple[Optional[float], float, str]] = {
    "1 minute": (60.0, 1.0, "Time relative to cursor (s)"),
    "10 minutes": (600.0, 60.0, "Time relative to cursor (min)"),
    "1 hour": (3600.0, 60.0, "Time relative to cursor (min)"),
    "1 day": (86400.0, 3600.0, "Time relative to cursor (hours)"),
    "Full Range": (None, 1.0, "Time relative to cursor"),
}

REPLAY_SPEEDS: Dict[str, float] = {
    "1x": 1.0,
    "5x": 5.0,
    "15x": 15.0,
    "60x": 60.0,
    "300x": 300.0,
}

JOINT_NAMES = [
    "J1: Base Yaw",
    "J2: Shoulder Pitch",
    "J3: Elbow Pitch",
    "J4: Wrist 1 Roll",
    "J5: Wrist 2 Pitch",
    "J6: Wrist 3 Roll",
]


def _format_ts(ts: float) -> str:
    return datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S")


def _format_duration(seconds: float) -> str:
    total_s = max(0, int(round(seconds)))
    hours, rem = divmod(total_s, 3600)
    mins, secs = divmod(rem, 60)
    return f"{hours:02d}:{mins:02d}:{secs:02d}"


def _auto_axis_spec(span_s: float) -> Tuple[float, str]:
    if span_s <= 120.0:
        return 1.0, "Time relative to cursor (s)"
    if span_s <= 7200.0:
        return 60.0, "Time relative to cursor (min)"
    if span_s <= 172800.0:
        return 3600.0, "Time relative to cursor (hours)"
    return 86400.0, "Time relative to cursor (days)"


class HistoricalGraphsPanel(QWidget):
    """14-plot past-timestamp replay panel backed by batched TelemetryManager queries."""

    def __init__(
        self,
        telemetry_manager: Optional[TelemetryManager] = None,
        operations_loader: Optional[Callable[[], List[TeleopOperationRecord]]] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._owns_manager = telemetry_manager is None
        self.manager = telemetry_manager if telemetry_manager is not None else TelemetryManager()
        self._operations_loader: Callable[[], List[TeleopOperationRecord]] = (
            operations_loader if operations_loader is not None else load_teleop_operations
        )

        limits = load_monitoring_limits()
        self.voltage_v: float = float(limits["voltage_v"])
        self.y_lim_current: Tuple[float, float] = limits["y_lim_current"]  # type: ignore[assignment]
        self.y_lim_current_j2: Tuple[float, float] = limits["y_lim_current_j2"]  # type: ignore[assignment]
        self.y_lim_temp: Tuple[float, float] = limits["y_lim_temp"]  # type: ignore[assignment]
        self.y_lim_power_motor: Tuple[float, float] = limits["y_lim_power_motor"]  # type: ignore[assignment]
        self.y_lim_power_j2: Tuple[float, float] = limits["y_lim_power_j2"]  # type: ignore[assignment]
        self.y_lim_power_total: Tuple[float, float] = limits["y_lim_power_total"]  # type: ignore[assignment]
        self.y_lim_lost_steps: Tuple[float, float] = limits["y_lim_lost_steps"]  # type: ignore[assignment]

        # Sliding high-res chunk cache (keeps 1-min and 10-min windows sharp across multi-day ranges)
        self._cache_bounds: Optional[Tuple[float, float]] = None
        self._cache_meta: Optional[Tuple[float, float, float, str]] = None
        self._last_axes_key: Optional[Tuple[float, float, str, str]] = None
        self._last_bounds_refresh_s: float = 0.0
        self._has_rendered_once: bool = False
        self._t_grids: Dict[str, np.ndarray] = {
            "arm_a": np.array([], dtype=float),
            "arm_b": np.array([], dtype=float),
        }
        self._series: Dict[str, Dict[int, np.ndarray]] = {"arm_a": {}, "arm_b": {}}
        self._total_power: Dict[str, np.ndarray] = {
            "arm_a": np.array([], dtype=float),
            "arm_b": np.array([], dtype=float),
        }

        self._playing: bool = False
        self._cursor_ts: float = time.time()
        self._last_tick_mono: Optional[float] = None

        self._build_ui()
        self.refresh_operations(preserve_selection=False)
        self._init_default_range()

        self._replay_timer = QTimer(self)
        self._replay_timer.setInterval(250)  # 4 Hz smooth playback without saturating Qt paints
        self._replay_timer.timeout.connect(self._on_replay_tick)

        self._apply_axes_limits()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # Control Bar (Multi-row compact layout to avoid widening the main mode tabs panel)
        ctrl_card = QFrame()
        ctrl_card.setStyleSheet(
            f"background-color: {DARK_PANEL_BG}; border: 1px solid #2d3748; border-radius: 6px;"
        )
        ctrl_vbox = QVBoxLayout(ctrl_card)
        ctrl_vbox.setContentsMargins(8, 6, 8, 6)
        ctrl_vbox.setSpacing(6)

        # Row 1: Info Type, Window Scale, Replay Speed
        row1 = QHBoxLayout()
        row1.setSpacing(8)

        row1.addWidget(QLabel("Info Type:"))
        self.combo_info_type = QComboBox()
        self.combo_info_type.addItems(["Ampere", "Temperature", "Power", "Lost Steps"])
        self.combo_info_type.currentIndexChanged.connect(self._on_params_changed)
        row1.addWidget(self.combo_info_type)

        row1.addWidget(QLabel("Window:"))
        self.combo_window = QComboBox()
        self.combo_window.addItems(list(WINDOW_OPTIONS.keys()))
        self.combo_window.setCurrentText("10 minutes")
        self.combo_window.currentIndexChanged.connect(self._on_params_changed)
        row1.addWidget(self.combo_window)

        row1.addWidget(QLabel("Speed:"))
        self.combo_speed = QComboBox()
        self.combo_speed.addItems(list(REPLAY_SPEEDS.keys()))
        self.combo_speed.setCurrentText("15x")
        row1.addWidget(self.combo_speed)
        row1.addStretch()
        ctrl_vbox.addLayout(row1)

        # Row 2: Recorded Operation Selector (from Delta-Pen Operation History)
        row_op = QHBoxLayout()
        row_op.setSpacing(8)

        row_op.addWidget(QLabel("Operation:"))
        self.combo_operation = QComboBox()
        # Keep box width compact so long operation timestamps do not widen the left panel
        self.combo_operation.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.combo_operation.setMinimumContentsLength(22)
        self.combo_operation.addItem("Custom Range", userData=None)
        self.combo_operation.currentIndexChanged.connect(self._on_operation_selected)
        row_op.addWidget(self.combo_operation, stretch=1)

        self.btn_refresh_ops = QPushButton("↻")
        self.btn_refresh_ops.setToolTip("Reload recorded operations from Operation History")
        self.btn_refresh_ops.setFixedWidth(28)
        self.btn_refresh_ops.setStyleSheet(
            f"background-color: {DARK_BUTTON_BG}; color: #cbd5e0; font-weight: 700; border-radius: 4px; padding: 4px;"
        )
        self.btn_refresh_ops.clicked.connect(lambda: self.refresh_operations(preserve_selection=True))
        row_op.addWidget(self.btn_refresh_ops)
        ctrl_vbox.addLayout(row_op)

        # Row 3: Start and End Date/Time pickers
        row2 = QHBoxLayout()
        row2.setSpacing(8)

        row2.addWidget(QLabel("Start:"))
        self.dt_start = QDateTimeEdit()
        self.dt_start.setDisplayFormat("yyyy-MM-dd HH:mm:ss")
        self.dt_start.setCalendarPopup(True)
        self.dt_start.dateTimeChanged.connect(self._on_range_edited)
        row2.addWidget(self.dt_start)

        row2.addWidget(QLabel("End:"))
        self.dt_end = QDateTimeEdit()
        self.dt_end.setDisplayFormat("yyyy-MM-dd HH:mm:ss")
        self.dt_end.setCalendarPopup(True)
        self.dt_end.dateTimeChanged.connect(self._on_range_edited)
        row2.addWidget(self.dt_end)
        row2.addStretch()
        ctrl_vbox.addLayout(row2)

        # Row 4: Playback buttons + Load DB Range
        row3 = QHBoxLayout()
        row3.setSpacing(8)

        self.btn_start = QPushButton("▶ Start")
        self.btn_start.setStyleSheet(
            "background-color: #2f855a; color: white; font-weight: 700; border-radius: 4px; padding: 4px 12px;"
        )
        self.btn_start.clicked.connect(self.start_replay)
        row3.addWidget(self.btn_start)

        self.btn_pause = QPushButton("⏸ Pause")
        self.btn_pause.setEnabled(False)
        self.btn_pause.setStyleSheet(
            "background-color: #975a16; color: #feebc8; font-weight: 700; border-radius: 4px; padding: 4px 12px;"
        )
        self.btn_pause.clicked.connect(self.pause_replay)
        row3.addWidget(self.btn_pause)

        self.btn_reset = QPushButton("↺ Reset")
        self.btn_reset.setStyleSheet(
            f"background-color: {DARK_BUTTON_BG}; color: #e2e8f0; font-weight: 600; border-radius: 4px; padding: 4px 10px;"
        )
        self.btn_reset.clicked.connect(self.reset_replay)
        row3.addWidget(self.btn_reset)

        row3.addStretch()

        self.btn_fill_bounds = QPushButton("Load DB Range")
        self.btn_fill_bounds.setStyleSheet(
            f"background-color: {DARK_BUTTON_BG}; color: #cbd5e0; font-size: 11px; border-radius: 4px; padding: 4px 10px;"
        )
        self.btn_fill_bounds.clicked.connect(self._apply_db_bounds)
        row3.addWidget(self.btn_fill_bounds)
        ctrl_vbox.addLayout(row3)

        # Row 5: Cursor readout + Scrub slider
        row4 = QHBoxLayout()
        row4.setSpacing(10)

        self.lbl_cursor = QLabel("Cursor: --")
        self.lbl_cursor.setStyleSheet("font-family: monospace; font-weight: 700; color: #63b3ed;")
        row4.addWidget(self.lbl_cursor)

        self.scrub_slider = QSlider(Qt.Horizontal)
        self.scrub_slider.setRange(0, 1000)
        self.scrub_slider.setValue(0)
        self.scrub_slider.valueChanged.connect(self._on_scrub_moved)
        row4.addWidget(self.scrub_slider, stretch=1)
        ctrl_vbox.addLayout(row4)

        # Row 6: Available DB bounds & selected operation info (wrapped)
        self.lbl_db_range = QLabel("DB Range: --")
        self.lbl_db_range.setWordWrap(True)
        self.lbl_db_range.setStyleSheet("color: #a0aec0; font-size: 11px;")
        ctrl_vbox.addWidget(self.lbl_db_range)

        self.lbl_op_info = QLabel("Operation: Custom time range")
        self.lbl_op_info.setWordWrap(True)
        self.lbl_op_info.setStyleSheet("color: #90cdf4; font-size: 11px;")
        ctrl_vbox.addWidget(self.lbl_op_info)
        root.addWidget(ctrl_card)

        # Scrollable 14-Plot Area matching MonitorMode layout
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        configure_scroll_area(scroll, repaint_on_scroll=False)
        scroll.viewport().setAttribute(Qt.WA_OpaquePaintEvent)

        content = QWidget()
        content_layout = QHBoxLayout(content)
        content_layout.setSpacing(8)

        self.plots_a: List[pg.PlotWidget] = []
        self.curves_a: List[pg.PlotDataItem] = []
        self.plots_b: List[pg.PlotWidget] = []
        self.curves_b: List[pg.PlotDataItem] = []

        col_a = QVBoxLayout()
        col_a.addWidget(QLabel(f"<b>Arm A Historical ({self.voltage_v:.0f}V NEMA 17)</b>"))
        for i in range(6):
            pw = pg.PlotWidget(title=f"Arm A — {JOINT_NAMES[i]}")
            pw.setMinimumHeight(120)
            self._configure_plot_widget(pw)
            self.plots_a.append(pw)
            self.curves_a.append(pw.plot(pen=pg.mkPen(color="#38bdf8", width=2)))
            col_a.addWidget(pw)
        col_a.addWidget(QLabel("<b>Arm A Total Power</b>"))
        self.total_power_plot_a = pg.PlotWidget(title="Arm A Total Power (W)")
        self.total_power_plot_a.setMinimumHeight(220)
        self._configure_plot_widget(self.total_power_plot_a)
        self.curve_total_a = self.total_power_plot_a.plot(pen=pg.mkPen(color="#38bdf8", width=2.5))
        col_a.addWidget(self.total_power_plot_a)

        col_b = QVBoxLayout()
        col_b.addWidget(QLabel(f"<b>Arm B Historical ({self.voltage_v:.0f}V NEMA 17)</b>"))
        for i in range(6):
            pw = pg.PlotWidget(title=f"Arm B — {JOINT_NAMES[i]}")
            pw.setMinimumHeight(120)
            self._configure_plot_widget(pw)
            self.plots_b.append(pw)
            self.curves_b.append(pw.plot(pen=pg.mkPen(color="#f6ad55", width=2)))
            col_b.addWidget(pw)
        col_b.addWidget(QLabel("<b>Arm B Total Power</b>"))
        self.total_power_plot_b = pg.PlotWidget(title="Arm B Total Power (W)")
        self.total_power_plot_b.setMinimumHeight(220)
        self._configure_plot_widget(self.total_power_plot_b)
        self.curve_total_b = self.total_power_plot_b.plot(pen=pg.mkPen(color="#f6ad55", width=2.5))
        col_b.addWidget(self.total_power_plot_b)

        content_layout.addLayout(col_a)
        content_layout.addLayout(col_b)
        scroll.setWidget(content)
        root.addWidget(scroll)

    @staticmethod
    def _configure_plot_widget(pw: pg.PlotWidget) -> None:
        pw.showGrid(x=True, y=True, alpha=0.3)
        pw.enableAutoRange(enable=False)
        pw.setMouseEnabled(x=False, y=False)
        pw.setMenuEnabled(False)
        pw.setAntialiasing(False)
        pw.setClipToView(True)
        # SQL already returns <= 450 points per chunk; avoid redundant CPU peak-downsampling per frame
        pw.setDownsampling(auto=False)

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self.refresh_operations(preserve_selection=True)
        if not self._has_rendered_once:
            self._has_rendered_once = True
            self._load_and_render_current()

    @staticmethod
    def _parse_operation_bounds(rec: TeleopOperationRecord) -> Optional[Tuple[float, float]]:
        """Convert operation record timestamps to epoch seconds, ensuring end > start."""
        try:
            start_ts = datetime.strptime(rec.started_at, "%Y-%m-%d %H:%M:%S").timestamp()
        except ValueError:
            return None

        try:
            end_ts = datetime.strptime(rec.ended_at, "%Y-%m-%d %H:%M:%S").timestamp()
        except ValueError:
            end_ts = start_ts

        if end_ts <= start_ts:
            dur = float(rec.duration_seconds) if rec.duration_seconds > 0 else 1.0
            end_ts = start_ts + max(1.0, round(dur))
        return start_ts, end_ts

    def _update_operation_info_label(self, rec: Optional[TeleopOperationRecord], total_ops: int) -> None:
        if rec is None:
            if total_ops == 0:
                self.lbl_op_info.setText("Operation: Custom time range (no recorded operations yet)")
            else:
                self.lbl_op_info.setText(
                    f"Operation: Custom time range ({total_ops} recorded operation{'s' if total_ops != 1 else ''} available)"
                )
            return
        self.lbl_op_info.setText(
            f"Op #{rec.operation_number}: {rec.started_at} → {rec.ended_at} "
            f"({_format_duration(rec.duration_seconds)} / {rec.duration_seconds:.1f}s)"
        )

    @Slot()
    def refresh_operations(self, preserve_selection: bool = True) -> None:
        """Reload completed Delta-Pen operations into the Operation selector dropdown."""
        selected_num: Optional[int] = None
        if preserve_selection:
            current_rec = self.combo_operation.currentData()
            if isinstance(current_rec, TeleopOperationRecord):
                selected_num = current_rec.operation_number

        try:
            records = list(self._operations_loader())
        except Exception as exc:
            logger.error(f"[HistoricalGraphsPanel] Failed to load teleop operations: {exc}")
            records = []

        self.combo_operation.blockSignals(True)
        self.combo_operation.clear()
        self.combo_operation.addItem("Custom Range", userData=None)

        restored_idx = 0
        for rec in reversed(records):
            label = f"#{rec.operation_number} ({rec.started_at} • {_format_duration(rec.duration_seconds)})"
            self.combo_operation.addItem(label, userData=rec)
            idx = self.combo_operation.count() - 1
            self.combo_operation.setItemData(
                idx,
                f"Operation #{rec.operation_number}\n"
                f"Start: {rec.started_at}\n"
                f"End: {rec.ended_at}\n"
                f"Duration: {_format_duration(rec.duration_seconds)} ({rec.duration_seconds:.1f}s)",
                Qt.ToolTipRole,
            )
            if selected_num is not None and rec.operation_number == selected_num:
                restored_idx = idx

        self.combo_operation.setCurrentIndex(restored_idx)
        self.combo_operation.blockSignals(False)

        active_rec = self.combo_operation.currentData()
        self._update_operation_info_label(
            active_rec if isinstance(active_rec, TeleopOperationRecord) else None,
            len(records),
        )

    def select_operation(self, operation_number: int) -> bool:
        """Jump Historical Graphs to the timestamp window of a recorded operation number."""
        self.refresh_operations(preserve_selection=False)
        for idx in range(1, self.combo_operation.count()):
            rec = self.combo_operation.itemData(idx)
            if isinstance(rec, TeleopOperationRecord) and rec.operation_number == operation_number:
                self.combo_operation.setCurrentIndex(idx)
                return True
        return False

    def _reset_operation_to_custom(self) -> None:
        if self.combo_operation.currentIndex() != 0:
            self.combo_operation.blockSignals(True)
            self.combo_operation.setCurrentIndex(0)
            self.combo_operation.blockSignals(False)
        self._update_operation_info_label(None, max(0, self.combo_operation.count() - 1))

    def _apply_operation_record(self, rec: TeleopOperationRecord) -> None:
        bounds = self._parse_operation_bounds(rec)
        if bounds is None:
            logger.warning(
                f"[HistoricalGraphsPanel] Invalid timestamps on Operation #{rec.operation_number}: "
                f"{rec.started_at} -> {rec.ended_at}"
            )
            self.lbl_op_info.setText(f"Op #{rec.operation_number}: Invalid recorded timestamp")
            return

        op_start_ts, op_end_ts = bounds
        self.pause_replay()
        self._set_datetime_range(op_start_ts, op_end_ts)

        # Show the entire operation [started_at, ended_at] right away at cursor = end_ts
        self.combo_window.blockSignals(True)
        self.combo_window.setCurrentText("Full Range")
        self.combo_window.blockSignals(False)
        self._cursor_ts = float(op_end_ts)
        self._last_axes_key = None
        self._cache_bounds = None
        self._update_operation_info_label(rec, max(0, self.combo_operation.count() - 1))
        self._load_and_render_current()

    @Slot(int)
    def _on_operation_selected(self, index: int) -> None:
        rec = self.combo_operation.itemData(index)
        if not isinstance(rec, TeleopOperationRecord):
            self._update_operation_info_label(None, max(0, self.combo_operation.count() - 1))
            return
        self._apply_operation_record(rec)

    def _init_default_range(self) -> None:
        bounds = self.manager.get_recorded_time_bounds()
        self._last_bounds_refresh_s = time.monotonic()
        now = time.time()
        if bounds is not None:
            min_ts, max_ts = bounds
            start_ts = max(min_ts, max_ts - 3600.0)
            end_ts = max_ts
            self.lbl_db_range.setText(f"DB Range: {_format_ts(min_ts)} → {_format_ts(max_ts)}")
        else:
            start_ts = now - 3600.0
            end_ts = now
            self.lbl_db_range.setText("DB Range: No samples yet")

        self._set_datetime_range(start_ts, end_ts)

    def _set_datetime_range(self, start_ts: float, end_ts: float) -> None:
        if end_ts <= start_ts:
            end_ts = start_ts + 60.0
        self.dt_start.blockSignals(True)
        self.dt_end.blockSignals(True)
        self.dt_start.setDateTime(QDateTime.fromSecsSinceEpoch(int(start_ts)))
        self.dt_end.setDateTime(QDateTime.fromSecsSinceEpoch(int(end_ts)))
        self.dt_start.blockSignals(False)
        self.dt_end.blockSignals(False)
        self._cursor_ts = float(start_ts)
        self._update_cursor_ui()

    def _apply_db_bounds(self) -> None:
        self.pause_replay()
        self._reset_operation_to_custom()
        bounds = self.manager.get_recorded_time_bounds()
        self._last_bounds_refresh_s = time.monotonic()
        if bounds is not None:
            min_ts, max_ts = bounds
            self.lbl_db_range.setText(f"DB Range: {_format_ts(min_ts)} → {_format_ts(max_ts)}")
            self._set_datetime_range(min_ts, max_ts)
            self._cache_bounds = None
            self._load_and_render_current()

    def _get_range_timestamps(self) -> Tuple[float, float]:
        start_ts = float(self.dt_start.dateTime().toSecsSinceEpoch())
        end_ts = float(self.dt_end.dateTime().toSecsSinceEpoch())
        if end_ts <= start_ts:
            end_ts = start_ts + 60.0
        return start_ts, end_ts

    def _get_window_spec(self, start_ts: float, end_ts: float) -> Tuple[float, float, str]:
        sel = self.combo_window.currentText()
        width_opt, divisor, label = WINDOW_OPTIONS.get(
            sel, (600.0, 60.0, "Time relative to cursor (min)")
        )
        if width_opt is None:
            span_s = max(2.0, end_ts - start_ts)
            divisor, label = _auto_axis_spec(span_s)
            return span_s, divisor, label
        return float(width_opt), divisor, label

    def _metric_key(self) -> str:
        info = self.combo_info_type.currentText().lower()
        if info == "ampere":
            return "current"
        if info == "temperature":
            return "temperature"
        if info == "lost steps":
            return "lost_steps"
        return "power"

    def _apply_axes_limits(self) -> None:
        start_ts, end_ts = self._get_range_timestamps()
        win_s, divisor, bottom_label = self._get_window_spec(start_ts, end_ts)
        info = self.combo_info_type.currentText().lower()

        axes_key = (win_s, divisor, bottom_label, info)
        if axes_key == self._last_axes_key:
            return
        self._last_axes_key = axes_key

        x_min = -(win_s / divisor)
        x_max = 0.0

        if info == "ampere":
            y_label = "Current (A)"
        elif info == "temperature":
            y_label = "Temperature (°C)"
        elif info == "lost steps":
            y_label = "Lost Steps"
        else:
            y_label = "Power (W)"

        for plots in (self.plots_a, self.plots_b):
            for idx, pw in enumerate(plots):
                if info == "ampere":
                    y_min, y_max = self.y_lim_current_j2 if idx == 1 else self.y_lim_current
                elif info == "temperature":
                    y_min, y_max = self.y_lim_temp
                elif info == "lost steps":
                    y_min, y_max = self.y_lim_lost_steps
                else:
                    y_min, y_max = self.y_lim_power_j2 if idx == 1 else self.y_lim_power_motor
                pw.setXRange(x_min, x_max, padding=0.0)
                pw.setYRange(y_min, y_max, padding=0.0)
                pw.setLabel("bottom", bottom_label)
                pw.setLabel("left", y_label)

        tp_min, tp_max = self.y_lim_power_total
        for pw in (self.total_power_plot_a, self.total_power_plot_b):
            pw.setXRange(x_min, x_max, padding=0.0)
            pw.setYRange(tp_min, tp_max, padding=0.0)
            pw.setLabel("bottom", bottom_label)
            pw.setLabel("left", "Total Power (W)")

    def _ensure_cached_data(self) -> None:
        start_ts, end_ts = self._get_range_timestamps()
        win_s, _, _ = self._get_window_spec(start_ts, end_ts)
        metric = self._metric_key()
        meta = (start_ts, end_ts, win_s, metric)

        if (
            self._cache_meta == meta
            and self._cache_bounds is not None
            and len(self._t_grids["arm_a"]) > 0
        ):
            c_left, c_right = self._cache_bounds
            if c_left <= (self._cursor_ts - win_s + 1.0) and (self._cursor_ts - 1.0) <= c_right:
                return

        # Fetch a focused sliding cache chunk centered around the cursor so
        # 1-minute and 10-minute windows always retain 1-second resolution.
        full_left = start_ts - win_s
        full_span = max(1.0, end_ts - full_left)
        chunk_span = min(full_span, max(win_s * 6.0, 600.0))

        c_start = max(full_left, self._cursor_ts - win_s * 1.5)
        c_end = min(end_ts, c_start + chunk_span)
        if c_end >= end_ts:
            c_start = max(full_left, c_end - chunk_span)

        t_a, joints_a, tot_a = self.manager.query_arm_points(
            "arm_a", c_start, c_end, metric=metric, max_points=450
        )
        t_b, joints_b, tot_b = self.manager.query_arm_points(
            "arm_b", c_start, c_end, metric=metric, max_points=450
        )

        self._t_grids["arm_a"] = np.asarray(t_a, dtype=float)
        self._t_grids["arm_b"] = np.asarray(t_b, dtype=float)
        self._series["arm_a"] = {j: np.asarray(joints_a[j], dtype=float) for j in range(1, 7)}
        self._series["arm_b"] = {j: np.asarray(joints_b[j], dtype=float) for j in range(1, 7)}
        self._total_power["arm_a"] = np.asarray(tot_a, dtype=float)
        self._total_power["arm_b"] = np.asarray(tot_b, dtype=float)
        self._cache_bounds = (c_start, c_end)
        self._cache_meta = meta

        # Throttle DB bounds refresh to at most once every 30s
        now_mono = time.monotonic()
        if (now_mono - self._last_bounds_refresh_s) >= 30.0:
            self._last_bounds_refresh_s = now_mono
            bounds = self.manager.get_recorded_time_bounds()
            if bounds is not None:
                self.lbl_db_range.setText(f"DB Range: {_format_ts(bounds[0])} → {_format_ts(bounds[1])}")

    def _render_frame(self) -> None:
        start_ts, end_ts = self._get_range_timestamps()
        win_s, divisor, _ = self._get_window_spec(start_ts, end_ts)
        left_ts = self._cursor_ts - win_s
        right_ts = self._cursor_ts

        for arm_name, curves, total_curve in (
            ("arm_a", self.curves_a, self.curve_total_a),
            ("arm_b", self.curves_b, self.curve_total_b),
        ):
            t_arr = self._t_grids[arm_name]
            if len(t_arr) == 0:
                continue
            # Include 1 boundary point outside on each side so clipped curves span edge-to-edge
            i0 = max(0, int(np.searchsorted(t_arr, left_ts, side="left")) - 1)
            i1 = min(len(t_arr), int(np.searchsorted(t_arr, right_ts, side="right")) + 1)
            if i1 <= i0:
                continue
            x_rel = (t_arr[i0:i1] - self._cursor_ts) / divisor
            for idx, curve in enumerate(curves):
                curve.setData(x_rel, self._series[arm_name][idx + 1][i0:i1])
            total_curve.setData(x_rel, self._total_power[arm_name][i0:i1])

    def _update_cursor_ui(self) -> None:
        self.lbl_cursor.setText(f"Cursor: {_format_ts(self._cursor_ts)}")
        start_ts, end_ts = self._get_range_timestamps()
        frac = (self._cursor_ts - start_ts) / max(1.0, end_ts - start_ts)
        slider_val = max(0, min(1000, int(round(frac * 1000.0))))
        if self.scrub_slider.value() != slider_val:
            self.scrub_slider.blockSignals(True)
            self.scrub_slider.setValue(slider_val)
            self.scrub_slider.blockSignals(False)

    def _load_and_render_current(self) -> None:
        self._has_rendered_once = True
        self._apply_axes_limits()
        self._ensure_cached_data()
        self._update_cursor_ui()
        self._render_frame()

    @Slot()
    def _on_params_changed(self) -> None:
        self._cache_bounds = None
        self._load_and_render_current()

    @Slot()
    def _on_range_edited(self) -> None:
        self._reset_operation_to_custom()
        start_ts, end_ts = self._get_range_timestamps()
        self._cursor_ts = max(start_ts, min(end_ts, self._cursor_ts))
        self._cache_bounds = None
        self._load_and_render_current()

    @Slot(int)
    def _on_scrub_moved(self, val: int) -> None:
        start_ts, end_ts = self._get_range_timestamps()
        self._cursor_ts = start_ts + (float(val) / 1000.0) * (end_ts - start_ts)
        self._ensure_cached_data()
        self._update_cursor_ui()
        self._render_frame()

    @Slot()
    def start_replay(self) -> None:
        """Start animated replay sweeping cursor from current position toward End Date/Time."""
        start_ts, end_ts = self._get_range_timestamps()
        if self._cursor_ts >= end_ts - 0.5:
            self._cursor_ts = start_ts
        self._load_and_render_current()
        self._playing = True
        self._last_tick_mono = time.monotonic()
        self.btn_start.setEnabled(False)
        self.btn_pause.setEnabled(True)
        self._replay_timer.start()

    @Slot()
    def pause_replay(self) -> None:
        """Pause historical replay at the current cursor timestamp."""
        self._playing = False
        self._last_tick_mono = None
        self._replay_timer.stop()
        self.btn_start.setEnabled(True)
        self.btn_pause.setEnabled(False)

    @Slot()
    def reset_replay(self) -> None:
        """Stop replay and jump cursor back to Start Date/Time."""
        self.pause_replay()
        start_ts, _ = self._get_range_timestamps()
        self._cursor_ts = start_ts
        self._load_and_render_current()

    @Slot()
    def _on_replay_tick(self) -> None:
        if not self._playing:
            return
        now_mono = time.monotonic()
        dt = 0.25 if self._last_tick_mono is None else max(0.05, min(1.0, now_mono - self._last_tick_mono))
        self._last_tick_mono = now_mono

        speed = REPLAY_SPEEDS.get(self.combo_speed.currentText(), 15.0)
        start_ts, end_ts = self._get_range_timestamps()
        self._cursor_ts = min(end_ts, self._cursor_ts + dt * speed)

        self._ensure_cached_data()
        self._update_cursor_ui()
        self._render_frame()

        if self._cursor_ts >= end_ts:
            self.pause_replay()

    def cleanup(self) -> None:
        self.pause_replay()
        if self._owns_manager:
            self.manager.stop()
