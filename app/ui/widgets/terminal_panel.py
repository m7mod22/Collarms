"""Quad-Terminal Lower Panel for Dual Robotic Arm Control System.

Implements Section 4 of UI Specification:
- Four terminals arranged 2 top, 2 bottom.
- Top terminals: Arm action / command sender with CLI input field (function caller).
- Bottom terminals: High-rate incoming sensor & encoder telemetry feed.
- Slide filter controls to hide specific message tags ([ENC], [TEMP], [PWR], [SAFETY])
  without dropping underlying backend data.
- "Unhide All" buttons to quickly restore view.
- Port selectors for left-side (Arm A) and right-side (Arm B) hardware connections.
"""

from __future__ import annotations

import logging
import threading
from collections import deque
from typing import Dict, List, Optional

from PySide6.QtCore import QTimer, Qt, Slot
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate, StreamChannel

logger = logging.getLogger(__name__)


class SingleTerminalView(QWidget):
    """Encapsulates a styled terminal console with capped line buffer."""

    def __init__(self, title: str, max_lines: int = 500, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.max_lines = max_lines
        self._buffer: deque[str] = deque(maxlen=max_lines)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(4)

        # Header bar
        self.header_layout = QHBoxLayout()
        self.header_layout.setContentsMargins(0, 0, 0, 0)
        self.lbl_title = QLabel(title)
        self.lbl_title.setStyleSheet("font-weight: 700; color: #63b3ed; font-size: 11px;")
        self.header_layout.addWidget(self.lbl_title)
        self.header_layout.addStretch()
        layout.addLayout(self.header_layout)

        # Text Console
        self.editor = QPlainTextEdit()
        self.editor.setReadOnly(True)
        self.editor.setMaximumBlockCount(max_lines)
        self.editor.setObjectName("terminalView")
        self.editor.setStyleSheet(
            "background-color: #0d0e12; color: #a0aec0; "
            "font-family: 'DejaVu Sans Mono', 'Consolas', monospace; font-size: 11px;"
        )
        layout.addWidget(self.editor)

    def append_line(self, line: str) -> None:
        self.editor.appendPlainText(line)

    def clear(self) -> None:
        self.editor.clear()


class QuadTerminalPanel(QWidget):
    """Lower-panel component hosting 4 terminals with stream routing and filtering."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links

        # High-rate batching queues
        self._queue_lock = threading.Lock()
        self._incoming_queue_a: List[str] = []
        self._incoming_queue_b: List[str] = []

        self._build_ui()
        self._init_streams()

        # Batch update timer at ~30 Hz (33ms)
        self.update_timer = QTimer(self)
        self.update_timer.timeout.connect(self._flush_batch_queues)
        self.update_timer.start(33)

    def _build_ui(self) -> None:
        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(6, 4, 6, 4)
        main_layout.setSpacing(6)

        # Top Bar: Port Selectors
        ports_row = QHBoxLayout()
        ports_row.setContentsMargins(4, 0, 4, 0)

        # Arm A Port Selection
        ports_row.addWidget(QLabel("Arm A Port:"))
        self.port_selector_a = QComboBox()
        self.port_selector_a.addItems(["/dev/ttyACM0", "/dev/ttyUSB0", "FakeArmLink (A)"])
        ports_row.addWidget(self.port_selector_a)

        ports_row.addStretch()

        # Arm B Port Selection
        ports_row.addWidget(QLabel("Arm B Port:"))
        self.port_selector_b = QComboBox()
        self.port_selector_b.addItems(["/dev/ttyACM1", "/dev/ttyUSB1", "FakeArmLink (B)"])
        ports_row.addWidget(self.port_selector_b)

        main_layout.addLayout(ports_row)

        # 2x2 Grid of Terminals
        grid = QGridLayout()
        grid.setSpacing(6)

        # 1. Top Left: Arm A Command Sender
        self.term_top_a = SingleTerminalView("Arm A — Actions & Commands (Sender)")
        self.top_a_container = QWidget()
        top_a_layout = QVBoxLayout(self.top_a_container)
        top_a_layout.setContentsMargins(0, 0, 0, 0)
        top_a_layout.addWidget(self.term_top_a)

        input_row_a = QHBoxLayout()
        self.input_top_a = QLineEdit()
        self.input_top_a.setPlaceholderText("Enter command (e.g. JOG 1 10, HOME, PING)...")
        self.btn_send_a = QPushButton("Send")
        self.btn_send_a.setMinimumWidth(64)
        input_row_a.addWidget(self.input_top_a)
        input_row_a.addWidget(self.btn_send_a)
        top_a_layout.addLayout(input_row_a)
        grid.addWidget(self.top_a_container, 0, 0)

        # 2. Top Right: Arm B Command Sender
        self.term_top_b = SingleTerminalView("Arm B — Actions & Commands (Sender)")
        self.top_b_container = QWidget()
        top_b_layout = QVBoxLayout(self.top_b_container)
        top_b_layout.setContentsMargins(0, 0, 0, 0)
        top_b_layout.addWidget(self.term_top_b)

        input_row_b = QHBoxLayout()
        self.input_top_b = QLineEdit()
        self.input_top_b.setPlaceholderText("Enter command (e.g. JOG 1 10, HOME, PING)...")
        self.btn_send_b = QPushButton("Send")
        self.btn_send_b.setMinimumWidth(64)
        input_row_b.addWidget(self.input_top_b)
        input_row_b.addWidget(self.btn_send_b)
        top_b_layout.addLayout(input_row_b)
        grid.addWidget(self.top_b_container, 0, 1)

        # 3. Bottom Left: Arm A Incoming Data Feed + Filter Panel
        self.term_bottom_a = SingleTerminalView("Arm A — Incoming Data (Sensors & Encoders)")
        self.filter_checks_a: Dict[str, QCheckBox] = {}
        filter_panel_a = QHBoxLayout()
        filter_panel_a.addWidget(QLabel("Show:"))
        for tag in ["ENC", "TEMP", "PWR", "SAFETY"]:
            chk = QCheckBox(tag)
            chk.setChecked(True)
            self.filter_checks_a[tag] = chk
            filter_panel_a.addWidget(chk)

        self.btn_unhide_a = QPushButton("Unhide All")
        self.btn_unhide_a.setMinimumWidth(85)
        self.btn_unhide_a.setStyleSheet("padding: 2px 8px; font-size: 11px;")
        self.btn_unhide_a.clicked.connect(lambda: self._unhide_all("arm_a"))
        filter_panel_a.addWidget(self.btn_unhide_a)
        filter_panel_a.addStretch()

        self.bot_a_container = QWidget()
        bot_a_layout = QVBoxLayout(self.bot_a_container)
        bot_a_layout.setContentsMargins(0, 0, 0, 0)
        bot_a_layout.addLayout(filter_panel_a)
        bot_a_layout.addWidget(self.term_bottom_a)
        grid.addWidget(self.bot_a_container, 1, 0)

        # 4. Bottom Right: Arm B Incoming Data Feed + Filter Panel
        self.term_bottom_b = SingleTerminalView("Arm B — Incoming Data (Sensors & Encoders)")
        self.filter_checks_b: Dict[str, QCheckBox] = {}
        filter_panel_b = QHBoxLayout()
        filter_panel_b.addWidget(QLabel("Show:"))
        for tag in ["ENC", "TEMP", "PWR", "SAFETY"]:
            chk = QCheckBox(tag)
            chk.setChecked(True)
            self.filter_checks_b[tag] = chk
            filter_panel_b.addWidget(chk)

        self.btn_unhide_b = QPushButton("Unhide All")
        self.btn_unhide_b.setMinimumWidth(85)
        self.btn_unhide_b.setStyleSheet("padding: 2px 8px; font-size: 11px;")
        self.btn_unhide_b.clicked.connect(lambda: self._unhide_all("arm_b"))
        filter_panel_b.addWidget(self.btn_unhide_b)
        filter_panel_b.addStretch()

        self.bot_b_container = QWidget()
        bot_b_layout = QVBoxLayout(self.bot_b_container)
        bot_b_layout.setContentsMargins(0, 0, 0, 0)
        bot_b_layout.addLayout(filter_panel_b)
        bot_b_layout.addWidget(self.term_bottom_b)
        grid.addWidget(self.bot_b_container, 1, 1)

        main_layout.addLayout(grid)

        # Connect sender triggers
        self.btn_send_a.clicked.connect(lambda: self._send_command("arm_a"))
        self.input_top_a.returnPressed.connect(lambda: self._send_command("arm_a"))
        self.btn_send_b.clicked.connect(lambda: self._send_command("arm_b"))
        self.input_top_b.returnPressed.connect(lambda: self._send_command("arm_b"))

    def set_layout_mode(self, mode: str) -> None:
        """Sets terminal visibility mode: 'four', 'two', or 'none'."""
        if mode == "four":
            self.top_a_container.show()
            self.top_b_container.show()
            self.bot_a_container.show()
            self.bot_b_container.show()
            self.show()
        elif mode == "two":
            self.top_a_container.hide()
            self.top_b_container.hide()
            self.bot_a_container.show()
            self.bot_b_container.show()
            self.show()
        elif mode == "none":
            self.hide()

    def _init_streams(self) -> None:
        """Subscribe to CommandGate router channels."""
        if hasattr(self.gate, "router") and self.gate.router:
            self.gate.router.subscribe(None, self._on_stream_msg)

    def _send_command(self, arm_name: str) -> None:
        line_edit = self.input_top_a if arm_name == "arm_a" else self.input_top_b
        term = self.term_top_a if arm_name == "arm_a" else self.term_top_b
        cmd_text = line_edit.text().strip()
        if not cmd_text:
            return

        term.append_line(f"> {cmd_text}")
        line_edit.clear()

        # Parse command. If user omitted arm name, inject it
        tokens = cmd_text.split()
        if tokens and tokens[0].upper() in ("JOG", "MOVE", "HOME", "GRIPPER", "CLEAR_FAULT", "CLEARFAULT"):
            if len(tokens) > 1 and tokens[1].lower() not in ("arm_a", "arm_b", "a", "b"):
                # Insert arm_name as token 1
                tokens.insert(1, arm_name)
                cmd_text = " ".join(tokens)

        from app.core.gate import SafetyState, parse_terminal_command
        try:
            parsed = parse_terminal_command(cmd_text)
            if not parsed:
                term.append_line("[WARN] Empty or ignored command")
                return

            target_arm, command_obj = parsed
            actual_arm = target_arm or arm_name
            viable, pred_state, pred_dist, viability_reason = self.gate.check_move_viability(
                actual_arm, command_obj
            )
            if not viable:
                term.append_line(f"[BLOCKED] {viability_reason}")
                return
            if self.gate.is_predictive_guard_enabled and pred_state == SafetyState.DANGER:
                term.append_line(
                    f"[WARN] DANGER zone predicted (air gap: {pred_dist:.1f} mm) — speed scaled to 80%."
                )

            accepted, reason = self.gate.submit_command(actual_arm, command_obj)
            if accepted:
                term.append_line(f"[OK] {command_obj.__class__.__name__} dispatched to {actual_arm.upper()}")
            else:
                term.append_line(f"[BLOCKED] {reason}")
        except Exception as exc:
            term.append_line(f"[ERROR] {exc}")

    def _on_stream_msg(self, tag: str, text: str) -> None:
        """Ingest incoming stream line safely into batch queue."""
        clean_tag = tag.strip("[]")
        target_arm = "arm_a"
        if "[ARM_B]" in text or "arm_b" in text.lower():
            target_arm = "arm_b"

        formatted = f"[{clean_tag}] {text}" if not text.startswith(f"[{clean_tag}]") else text
        with self._queue_lock:
            if target_arm == "arm_a":
                self._incoming_queue_a.append((clean_tag, formatted))
            else:
                self._incoming_queue_b.append((clean_tag, formatted))

    @Slot()
    def _flush_batch_queues(self) -> None:
        """Batch-append lines to keep the UI smooth at 30Hz."""
        action_tags = ("TX", "ACK", "ACHIEVED", "FAULT", "CMD", "STOP", "GATE")

        with self._queue_lock:
            lines_a = self._incoming_queue_a[:] if self._incoming_queue_a else []
            self._incoming_queue_a.clear()
            lines_b = self._incoming_queue_b[:] if self._incoming_queue_b else []
            self._incoming_queue_b.clear()

        if lines_a:
            for tag, text in lines_a:
                if tag in action_tags:
                    self.term_top_a.append_line(text)
                else:
                    chk_key = "SAFETY" if tag in ("SAFETY", "STATUS") else tag
                    chk = self.filter_checks_a.get(chk_key)
                    if chk is None or chk.isChecked():
                        self.term_bottom_a.append_line(text)

        if lines_b:
            for tag, text in lines_b:
                if tag in action_tags:
                    self.term_top_b.append_line(text)
                else:
                    chk_key = "SAFETY" if tag in ("SAFETY", "STATUS") else tag
                    chk = self.filter_checks_b.get(chk_key)
                    if chk is None or chk.isChecked():
                        self.term_bottom_b.append_line(text)

    def _unhide_all(self, arm_name: str) -> None:
        checks = self.filter_checks_a if arm_name == "arm_a" else self.filter_checks_b
        for chk in checks.values():
            chk.setChecked(True)
