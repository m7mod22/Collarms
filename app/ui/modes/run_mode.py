"""Mode 4: Run Program Mode.

Implements execution control and live monitoring:
- Program selection from storage.
- Execution controls: Start, Pause, Resume, Stop.
- Loop toggle and cycle counter.
- Speed scaling modifier.
- Dual-lane command table with live row-by-row concurrent execution highlighting.
- Safety / Gate fault alert banner.
"""

from __future__ import annotations

import logging
from typing import Dict, List, Optional

from PySide6.QtCore import QObject, Qt, Signal, Slot
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate, SafetyState
from app.core.program import (
    ProgramRunner,
    ProgramState,
    ProgramValidator,
    TwoLaneProgram,
)
from app.core.storage import ProgramRecord, StorageManager
from app.ui.widgets.command_table import CommandTableWidget

logger = logging.getLogger(__name__)


class RunnerBridgeSignals(QObject):
    """Bridge runner thread callbacks into Qt UI main thread."""

    highlight_emitted = Signal(str, int, bool)   # arm_name, index, active
    state_changed = Signal(str, str)             # state_value, message
    cycle_updated = Signal(int)                  # cycle_count


class RunProgramMode(QWidget):
    """Run Program Mode page controlling automated execution."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links
        self.storage = StorageManager()
        self.runner = ProgramRunner(gate=self.gate)

        self.signals = RunnerBridgeSignals()
        self._build_ui()
        self._wire_signals()
        self._refresh_program_list()

    def _build_ui(self) -> None:
        root_layout = QVBoxLayout(self)
        root_layout.setContentsMargins(0, 0, 0, 0)

        from app.ui.theme import configure_scroll_area

        self.scroll_area = QScrollArea(self)
        self.scroll_area.setWidgetResizable(True)
        configure_scroll_area(self.scroll_area)

        scroll_content = QWidget()
        scroll_content.setMinimumWidth(850)
        layout = QVBoxLayout(scroll_content)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(10)

        # 1. Top Controls Bar: Program Selector (Row 1) & Playback Controls (Row 2)
        top_card = QFrame()
        top_card.setStyleSheet("background-color: #1e212b; border: 1px solid #2d3748; border-radius: 8px; padding: 6px;")
        card_layout = QVBoxLayout(top_card)
        card_layout.setContentsMargins(10, 8, 10, 8)
        card_layout.setSpacing(10)

        # Row 1: Program Selector & Options
        row1 = QHBoxLayout()
        row1.setSpacing(10)
        lbl_p = QLabel("Program:")
        lbl_p.setStyleSheet("font-weight: 700; color: #a0aec0; font-size: 13px;")
        row1.addWidget(lbl_p)

        self.combo_programs = QComboBox()
        self.combo_programs.setMinimumWidth(220)
        self.combo_programs.setMinimumHeight(30)
        row1.addWidget(self.combo_programs)

        self.btn_load = QPushButton("Load Program")
        self.btn_load.setMinimumHeight(30)
        self.btn_load.setMinimumWidth(110)
        self.btn_load.clicked.connect(self._on_load_selected)
        row1.addWidget(self.btn_load)

        self.btn_refresh = QPushButton("↻ Refresh")
        self.btn_refresh.setMinimumHeight(30)
        self.btn_refresh.setMinimumWidth(90)
        self.btn_refresh.clicked.connect(self._refresh_program_list)
        row1.addWidget(self.btn_refresh)

        row1.addSpacing(24)

        # Loop checkbox & Cycle Counter
        self.chk_loop = QCheckBox("Loop Execution")
        self.chk_loop.toggled.connect(self._on_loop_toggled)
        row1.addWidget(self.chk_loop)

        self.lbl_cycle = QLabel("Cycle: 0")
        self.lbl_cycle.setStyleSheet("font-weight: 700; color: #63b3ed; font-size: 13px; margin-left: 8px;")
        row1.addWidget(self.lbl_cycle)

        row1.addStretch()
        card_layout.addLayout(row1)

        # Row 2: Execution Controls & Speed Slider
        row2 = QHBoxLayout()
        row2.setSpacing(10)

        self.btn_start = QPushButton("▶ Start")
        self.btn_start.setMinimumHeight(34)
        self.btn_start.setMinimumWidth(100)
        self.btn_start.setStyleSheet("background-color: #22543d; color: #68d391; font-weight: 800; font-size: 13px;")

        self.btn_pause = QPushButton("⏸ Pause")
        self.btn_pause.setMinimumHeight(34)
        self.btn_pause.setMinimumWidth(90)

        self.btn_resume = QPushButton("⏵ Resume")
        self.btn_resume.setMinimumHeight(34)
        self.btn_resume.setMinimumWidth(90)

        self.btn_stop = QPushButton("⏹ Stop")
        self.btn_stop.setMinimumHeight(34)
        self.btn_stop.setMinimumWidth(100)
        self.btn_stop.setStyleSheet("background-color: #742a2a; color: #fc8181; font-weight: 800; font-size: 13px;")

        self.btn_pause.setEnabled(False)
        self.btn_resume.setEnabled(False)
        self.btn_stop.setEnabled(False)

        for b in (self.btn_start, self.btn_pause, self.btn_resume, self.btn_stop):
            row2.addWidget(b)

        row2.addSpacing(24)

        # Speed scaling slider
        lbl_s = QLabel("Speed Override:")
        lbl_s.setStyleSheet("font-weight: 600; color: #a0aec0;")
        row2.addWidget(lbl_s)

        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(10, 100)
        self.speed_slider.setValue(100)
        self.speed_slider.setMinimumWidth(140)
        self.speed_slider.setMaximumWidth(220)
        self.lbl_speed_val = QLabel("100%")
        self.lbl_speed_val.setStyleSheet("font-weight: 700; color: #cbd5e0; min-width: 45px;")
        self.speed_slider.valueChanged.connect(self._on_speed_slider_changed)
        row2.addWidget(self.speed_slider)
        row2.addWidget(self.lbl_speed_val)

        row2.addStretch()
        card_layout.addLayout(row2)

        layout.addWidget(top_card)

        # 2. Safety / Fault Banner (Hidden when SAFE)
        self.banner = QFrame()
        self.banner.setStyleSheet("background-color: #744210; border: 1px solid #d69e2e; border-radius: 6px; padding: 6px;")
        banner_layout = QHBoxLayout(self.banner)
        banner_layout.setContentsMargins(8, 2, 8, 2)
        self.lbl_banner = QLabel("⚠️ Safety state changed: Speed is limited.")
        self.lbl_banner.setStyleSheet("font-weight: 700; color: #fbd38d;")
        banner_layout.addWidget(self.lbl_banner)
        banner_layout.addStretch()
        self.banner.hide()
        layout.addWidget(self.banner)

        # 3. Dual-Lane Command Table (Live Execution Tracking)
        self.table_widget = CommandTableWidget(self)
        self.table_widget.setMinimumHeight(350)
        layout.addWidget(self.table_widget)

        self.scroll_area.setWidget(scroll_content)
        root_layout.addWidget(self.scroll_area)

    def _wire_signals(self) -> None:
        self.btn_start.clicked.connect(self._on_start_clicked)
        self.btn_pause.clicked.connect(self._on_pause_clicked)
        self.btn_resume.clicked.connect(self._on_resume_clicked)
        self.btn_stop.clicked.connect(self._on_stop_clicked)

        # Connect runner callbacks
        self.runner.add_highlight_listener(
            lambda arm, cmd_id, idx, active: self.signals.highlight_emitted.emit(arm, idx, active)
        )
        self.runner.add_state_listener(
            lambda state, msg: self.signals.state_changed.emit(state.value, msg)
        )

        # Connect Qt signals to UI slots
        self.signals.highlight_emitted.connect(self._on_highlight_received)
        self.signals.state_changed.connect(self._on_state_changed_received)

        # Gate listener for safety banner
        self.gate.add_listener(self._on_gate_state_changed)

    def _refresh_program_list(self) -> None:
        self.combo_programs.clear()
        programs = self.storage.list_programs()
        self.combo_programs.addItems([p.name for p in programs])

    def _on_load_selected(self) -> None:
        prog_name = self.combo_programs.currentText()
        if not prog_name:
            return
        rec = self.storage.load_program(prog_name)
        if rec:
            data = {"name": rec.name, "description": rec.description, "lanes": rec.lanes}
            prog = TwoLaneProgram.from_dict(data)
            self.load_program_object(prog)

    def load_program_object(self, program: TwoLaneProgram) -> None:
        validation = self.runner.load_program(program)
        if not validation.valid:
            QMessageBox.critical(self, "Invalid Program", f"Validation failed: {', '.join(validation.errors)}")
            return
        self.table_widget.load_program(program)
        self.lbl_cycle.setText(f"Cycle: {self.runner.cycle_count}")

    def _on_start_clicked(self) -> None:
        if not self.runner.program:
            QMessageBox.warning(self, "No Program", "Please load a program first.")
            return

        success = self.runner.start()
        if success:
            self._update_controls_for_state(ProgramState.RUNNING)

    def _on_pause_clicked(self) -> None:
        self.runner.pause()
        self._update_controls_for_state(ProgramState.PAUSED)

    def _on_resume_clicked(self) -> None:
        self.runner.resume()
        self._update_controls_for_state(ProgramState.RUNNING)

    def _on_stop_clicked(self) -> None:
        self.runner.stop()
        self._update_controls_for_state(ProgramState.STOPPED)

    def _on_loop_toggled(self, checked: bool) -> None:
        self.runner.loop = checked

    def _on_speed_slider_changed(self, value: int) -> None:
        self.lbl_speed_val.setText(f"{value}%")
        # Global speed scaling
        if self.runner.program:
            scale = value / 100.0
            self.runner.program.global_speed_deg_s = 30.0 * scale

    @Slot(str, int, bool)
    def _on_highlight_received(self, arm_name: str, index: int, active: bool) -> None:
        """Live highlight of currently running step in dual-lane table."""
        list_widget = self.table_widget.list_arm_a if arm_name == "arm_a" else self.table_widget.list_arm_b
        if 0 <= index < list_widget.count():
            item = list_widget.item(index)
            if active:
                item.setBackground(QColor("#22543d"))  # Green executing
                item.setForeground(QColor("#ffffff"))
                list_widget.scrollToItem(item)
            else:
                item.setBackground(QColor("#1a202c"))  # Completed / normal
                item.setForeground(QColor("#a0aec0"))

        self.lbl_cycle.setText(f"Cycle: {self.runner.cycle_count}")

    @Slot(str, str)
    def _on_state_changed_received(self, state_val: str, msg: str) -> None:
        try:
            state = ProgramState(state_val)
            self._update_controls_for_state(state)
        except Exception:
            pass

    def _update_controls_for_state(self, state: ProgramState) -> None:
        if state == ProgramState.RUNNING:
            self.btn_start.setEnabled(False)
            self.btn_pause.setEnabled(True)
            self.btn_resume.setEnabled(False)
            self.btn_stop.setEnabled(True)
        elif state == ProgramState.PAUSED:
            self.btn_start.setEnabled(False)
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(True)
            self.btn_stop.setEnabled(True)
        else:  # IDLE, COMPLETED, STOPPED
            self.btn_start.setEnabled(True)
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(False)
            self.btn_stop.setEnabled(False)

        main_win = self.window()
        if hasattr(main_win, "_update_arm_state_badge"):
            if state == ProgramState.RUNNING:
                main_win._update_arm_state_badge("arm_a", "RUNNING")
                main_win._update_arm_state_badge("arm_b", "RUNNING")
            elif state in (ProgramState.STOPPED, ProgramState.COMPLETED, ProgramState.IDLE):
                main_win._update_arm_state_badge("arm_a", "IDLE")
                main_win._update_arm_state_badge("arm_b", "IDLE")


    def cleanup(self) -> None:
        """Unregister gate listener on widget close/teardown."""
        try:
            self.gate.remove_listener(self._on_gate_state_changed)
        except Exception:
            pass

    def closeEvent(self, event) -> None:
        self.cleanup()
        super().closeEvent(event)

    def _on_gate_state_changed(self, safety_state: SafetyState, estop: bool, min_dist: float) -> None:
        try:
            if estop:
                self.banner.setStyleSheet("background-color: #742a2a; border: 1px solid #e53e3e; border-radius: 6px; padding: 6px;")
                self.lbl_banner.setText("🚨 EMERGENCY STOP ACTIVATED — Automated motion halted.")
                self.banner.show()
            elif safety_state == SafetyState.STOP:
                self.banner.setStyleSheet("background-color: #742a2a; border: 1px solid #e53e3e; border-radius: 6px; padding: 6px;")
                self.lbl_banner.setText("⛔ COLLISION STOP DETECTED — Program runner suspended.")
                self.banner.show()
            elif safety_state in (SafetyState.SLOW, SafetyState.CLOSE, SafetyState.DANGER):
                self.banner.setStyleSheet("background-color: #744210; border: 1px solid #d69e2e; border-radius: 6px; padding: 6px;")
                self.lbl_banner.setText(f"⚠️ Proximity Warning ({min_dist:.1f} mm) — Speed scaled down.")
                self.banner.show()
            else:
                self.banner.hide()
        except RuntimeError:
            # Widget already deleted during shutdown
            self.cleanup()
