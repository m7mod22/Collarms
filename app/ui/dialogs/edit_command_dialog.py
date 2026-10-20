"""Edit Command Parameters Dialog."""

from __future__ import annotations

from typing import Optional

from PySide6.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QHBoxLayout,
    QLabel,
    QRadioButton,
    QVBoxLayout,
    QWidget,
)

from app.core.program import CommandActionType, MotionPathType, ProgramCommand, SpeedMode, WaitCondition


class EditCommandDialog(QDialog):
    """Dialog allowing user to edit parameters of a taught point or action."""

    def __init__(self, cmd: ProgramCommand, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.cmd = cmd
        self.setWindowTitle(f"Edit {cmd.arm_name.upper()} Command ({cmd.action_type.value})")
        self.resize(360, 220)

        layout = QVBoxLayout(self)

        if cmd.action_type == CommandActionType.POINT:
            row_path = QHBoxLayout()
            row_path.addWidget(QLabel("Path Type:"))
            self.combo_path = QComboBox()
            self.combo_path.addItems([
                "Point to point",
                "Linear motion",
                "Circular path midpoint",
                "Circular path",
            ])
            # Set current
            cur_path = cmd.path_type.value.replace("_", " ").title()
            for i in range(self.combo_path.count()):
                if self.combo_path.itemText(i).lower() == cur_path.lower():
                    self.combo_path.setCurrentIndex(i)
                    break
            row_path.addWidget(self.combo_path)
            layout.addLayout(row_path)

            row_speed = QHBoxLayout()
            row_speed.addWidget(QLabel("Speed:"))
            self.spin_speed = QDoubleSpinBox()
            self.spin_speed.setRange(1.0, 150.0)
            self.spin_speed.setValue(cmd.speed_value)
            self.spin_speed.setSuffix(" deg/s")
            row_speed.addWidget(self.spin_speed)
            layout.addLayout(row_speed)

        elif cmd.action_type == CommandActionType.WAIT:
            row_wait = QHBoxLayout()
            row_wait.addWidget(QLabel("Wait Duration:"))
            self.spin_wait = QDoubleSpinBox()
            self.spin_wait.setRange(0.1, 300.0)
            self.spin_wait.setValue(cmd.wait_duration_s)
            self.spin_wait.setSuffix(" s")
            row_wait.addWidget(self.spin_wait)
            layout.addLayout(row_wait)

        elif cmd.action_type == CommandActionType.WAIT_FOR_ARM:
            row_cond = QHBoxLayout()
            self.radio_start = QRadioButton("Until Starts")
            self.radio_finish = QRadioButton("Until Finished")
            if cmd.target_condition == WaitCondition.ON_START:
                self.radio_start.setChecked(True)
            else:
                self.radio_finish.setChecked(True)
            row_cond.addWidget(self.radio_start)
            row_cond.addWidget(self.radio_finish)
            layout.addLayout(row_cond)

        elif cmd.action_type == CommandActionType.GRIPPER_CLOSE:
            row_grip = QHBoxLayout()
            row_grip.addWidget(QLabel("Closing Stroke:"))
            self.spin_grip = QDoubleSpinBox()
            self.spin_grip.setRange(0.0, 100.0)
            self.spin_grip.setValue(cmd.gripper_distance_mm)
            self.spin_grip.setSuffix(" mm")
            row_grip.addWidget(self.spin_grip)
            layout.addLayout(row_grip)

        else:
            layout.addWidget(QLabel("No editable parameters for Open Gripper action."))

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self._save_and_accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _save_and_accept(self) -> None:
        if self.cmd.action_type == CommandActionType.POINT:
            p_text = self.combo_path.currentText()
            if p_text == "Point to point":
                self.cmd.path_type = MotionPathType.POINT_TO_POINT
            elif p_text == "Linear motion":
                self.cmd.path_type = MotionPathType.LINEAR
            elif p_text == "Circular path midpoint":
                self.cmd.path_type = MotionPathType.CIRCULAR_MIDPOINT
            else:
                self.cmd.path_type = MotionPathType.CIRCULAR
            self.cmd.speed_value = self.spin_speed.value()

        elif self.cmd.action_type == CommandActionType.WAIT:
            self.cmd.wait_duration_s = self.spin_wait.value()

        elif self.cmd.action_type == CommandActionType.WAIT_FOR_ARM:
            self.cmd.target_condition = (
                WaitCondition.ON_START if self.radio_start.isChecked() else WaitCondition.ON_FINISH
            )

        elif self.cmd.action_type == CommandActionType.GRIPPER_CLOSE:
            self.cmd.gripper_distance_mm = self.spin_grip.value()

        self.accept()
