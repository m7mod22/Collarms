"""Dual-Lane Command Table Widget for Teach and Run Modes.

Implements Section 3.2 of UI Specification:
- A table with two columns, one per arm.
- Each column lists that arm's commands (points and actions), numbered Command 1 to Command x.
- Points display joint angles, end-effector X, Y, Z, path type, and speed modifier.
- Actions display action-specific parameters (wait time, wait-for-arm reference, gripper mm).
"""

from __future__ import annotations

import logging
from typing import Callable, Optional, Tuple

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from app.core.program import (
    CommandActionType,
    MotionPathType,
    ProgramCommand,
    TwoLaneProgram,
    WaitCondition,
)

logger = logging.getLogger(__name__)


def format_command_text(index: int, cmd: ProgramCommand, program: Optional[TwoLaneProgram] = None) -> str:
    """Format command display line according to spec."""
    cmd_num = index + 1
    if cmd.action_type == CommandActionType.POINT:
        angles_str = ", ".join(f"{a:.1f}°" for a in cmd.joint_angles_deg)
        xyz = cmd.cartesian_xyz_mm if len(cmd.cartesian_xyz_mm) >= 3 else [0.0, 0.0, 0.0]
        xyz_str = f"({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm"
        path_name = cmd.path_type.value.replace("_", " ").title()
        speed_str = f"{cmd.speed_deg_s:.1f} deg/s"
        return f"Cmd {cmd_num}: POINT\n  Joints: [{angles_str}]\n  XYZ: {xyz_str}\n  Path: {path_name} | Speed: {speed_str}"

    elif cmd.action_type == CommandActionType.WAIT:
        return f"Cmd {cmd_num}: ACTION — Wait\n  Duration: {cmd.wait_seconds:.2f} s"

    elif cmd.action_type == CommandActionType.WAIT_FOR_ARM:
        target_str = "Unknown"
        if program and cmd.target_command_id:
            other_cmds = program.arm_b_commands if cmd.target_arm == "arm_b" else program.arm_a_commands
            for i, c in enumerate(other_cmds):
                if c.command_id == cmd.target_command_id:
                    target_str = f"Cmd {i + 1}"
                    break
        other_arm = "Arm B" if cmd.target_arm == "arm_b" else "Arm A"
        cond_str = "Until Starts" if cmd.target_condition == WaitCondition.ON_START else "Until Finished"
        return f"Cmd {cmd_num}: ACTION — Wait for {other_arm}\n  Target: {target_str} ({cond_str})"

    elif cmd.action_type == CommandActionType.GRIPPER_CLOSE:
        return f"Cmd {cmd_num}: ACTION — Close Gripper\n  Closing Distance: {cmd.gripper_distance_mm:.1f} mm"

    elif cmd.action_type == CommandActionType.GRIPPER_OPEN:
        return f"Cmd {cmd_num}: ACTION — Open Gripper"

    return f"Cmd {cmd_num}: {cmd.action_type.value}"


class CommandTableWidget(QWidget):
    """Two-column table displaying Arm A and Arm B commands side-by-side."""

    selection_changed = Signal(str, int)  # (arm_name, row_index)

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.program: Optional[TwoLaneProgram] = None

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        # Arm A Column
        grp_a = QGroupBox("Arm A Commands")
        layout_a = QVBoxLayout(grp_a)
        layout_a.setContentsMargins(4, 4, 4, 4)
        self.list_arm_a = QListWidget()
        self.list_arm_a.setSelectionMode(QAbstractItemView.SingleSelection)
        self.list_arm_a.setWordWrap(True)
        self.list_arm_a.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.list_arm_a.setStyleSheet(
            "QListWidget::item { padding: 6px; border-bottom: 1px solid #2d3748; line-height: 1.3; }"
            "QListWidget::item:selected { background-color: #2b6cb0; color: white; }"
        )
        layout_a.addWidget(self.list_arm_a)
        layout.addWidget(grp_a)

        # Arm B Column
        grp_b = QGroupBox("Arm B Commands")
        layout_b = QVBoxLayout(grp_b)
        layout_b.setContentsMargins(4, 4, 4, 4)
        self.list_arm_b = QListWidget()
        self.list_arm_b.setSelectionMode(QAbstractItemView.SingleSelection)
        self.list_arm_b.setWordWrap(True)
        self.list_arm_b.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.list_arm_b.setStyleSheet(
            "QListWidget::item { padding: 6px; border-bottom: 1px solid #2d3748; line-height: 1.3; }"
            "QListWidget::item:selected { background-color: #2b6cb0; color: white; }"
        )
        layout_b.addWidget(self.list_arm_b)
        layout.addWidget(grp_b)

        # Signal connections
        self.list_arm_a.currentRowChanged.connect(lambda row: self._on_row_selected("arm_a", row))
        self.list_arm_b.currentRowChanged.connect(lambda row: self._on_row_selected("arm_b", row))

    def _on_row_selected(self, arm_name: str, row: int) -> None:
        if row >= 0:
            # Deselect the other column to enforce single selection across lanes
            other_list = self.list_arm_b if arm_name == "arm_a" else self.list_arm_a
            other_list.blockSignals(True)
            other_list.clearSelection()
            other_list.setCurrentRow(-1)
            other_list.blockSignals(False)

            self.selection_changed.emit(arm_name, row)

    def load_program(self, program: TwoLaneProgram) -> None:
        """Populate both lists from a TwoLaneProgram."""
        self.program = program
        self.refresh()

    def refresh(self) -> None:
        """Refresh contents of both list columns."""
        if not self.program:
            self.list_arm_a.clear()
            self.list_arm_b.clear()
            return

        # Preserve selection if possible
        sel_arm, sel_row = self.get_selected_arm_and_index()

        self.list_arm_a.blockSignals(True)
        self.list_arm_a.clear()
        for i, cmd in enumerate(self.program.arm_a_commands):
            item = QListWidgetItem(format_command_text(i, cmd, self.program))
            self.list_arm_a.addItem(item)
        self.list_arm_a.blockSignals(False)

        self.list_arm_b.blockSignals(True)
        self.list_arm_b.clear()
        for i, cmd in enumerate(self.program.arm_b_commands):
            item = QListWidgetItem(format_command_text(i, cmd, self.program))
            self.list_arm_b.addItem(item)
        self.list_arm_b.blockSignals(False)

        if sel_arm == "arm_a" and 0 <= sel_row < self.list_arm_a.count():
            self.list_arm_a.setCurrentRow(sel_row)
        elif sel_arm == "arm_b" and 0 <= sel_row < self.list_arm_b.count():
            self.list_arm_b.setCurrentRow(sel_row)

    def get_selected_arm_and_index(self) -> Tuple[Optional[str], Optional[int]]:
        """Returns (arm_name, row_index) of currently selected item, or (None, None)."""
        row_a = self.list_arm_a.currentRow()
        if row_a >= 0:
            return "arm_a", row_a
        row_b = self.list_arm_b.currentRow()
        if row_b >= 0:
            return "arm_b", row_b
        return None, None
