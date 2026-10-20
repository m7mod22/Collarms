"""Deadlock Detection Warning Dialog."""

from __future__ import annotations

from typing import List, Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QLabel,
    QPlainTextEdit,
    QVBoxLayout,
    QWidget,
)

from app.core.program import ProgramCommand


class DeadlockDialog(QDialog):
    """Modal alert warning of circular cross-lane wait dependencies."""

    def __init__(self, cycle: List[ProgramCommand], parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setWindowTitle("Waiting Deadlock Detected")
        self.resize(480, 260)

        layout = QVBoxLayout(self)

        title = QLabel("⚠️ Waiting Deadlock Detected between Arm A and Arm B!")
        title.setStyleSheet("font-size: 14px; font-weight: 800; color: #fc8181;")
        layout.addWidget(title)

        desc = QLabel(
            "The program contains circular wait dependencies that would cause both arms "
            "to freeze indefinitely waiting for each other. Please modify the wait conditions "
            "before saving or executing."
        )
        desc.setWordWrap(True)
        desc.setStyleSheet("color: #e2e8f0; font-size: 12px;")
        layout.addWidget(desc)

        # Cycle details box
        cycle_box = QPlainTextEdit()
        cycle_box.setReadOnly(True)
        cycle_box.setMaximumHeight(90)
        cycle_box.setStyleSheet(
            "background-color: #1a202c; color: #f6ad55; font-family: monospace; font-size: 11px;"
        )

        lines = ["Circular dependency cycle:"]
        for i, cmd in enumerate(cycle):
            lines.append(f"  Step {i + 1}: [{cmd.arm_name.upper()}] Command ID {cmd.command_id[:8]}... (Action: {cmd.action_type.value})")
        lines.append("  ==> Cycle closes back on itself.")
        cycle_box.setPlainText("\n".join(lines))
        layout.addWidget(cycle_box)

        btn_box = QDialogButtonBox(QDialogButtonBox.Ok)
        btn_box.accepted.connect(self.accept)
        layout.addWidget(btn_box)
