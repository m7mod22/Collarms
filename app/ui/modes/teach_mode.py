"""Mode 3: Teach Mode.

Implements Section 3 of UI Specification:
- Dual-Lane Command Table (Arm A & Arm B).
- Add Point with path types (P2P, Linear, Circular Midpoint, Circular) & Speed modifiers.
- Add Action (Wait, Wait for other arm, Close gripper mm, Open gripper).
- Command operations: Retake, Edit, Move Up, Move Down, Remove, Clear All.
- Embedded Manual Jog Panel with layout adapting to ROS2 visualization visibility.
- Program Persistence: Load, Save, Save As with deadlock cycle detection.
"""

from __future__ import annotations

import logging
from typing import Dict, List, Optional, Tuple

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QButtonGroup,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QRadioButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.kinematics import ArmKinematicParams, ArmKinematics
from app.core.program import (
    CommandActionType,
    MotionPathType,
    ProgramCommand,
    ProgramValidator,
    SpeedMode,
    TwoLaneProgram,
    WaitCondition,
)
from app.core.storage import ProgramRecord, StorageManager
from app.ui.widgets.command_table import CommandTableWidget
from app.ui.widgets.jog_panel import JogPanel

logger = logging.getLogger(__name__)


class TeachMode(QWidget):
    """Teach Mode page embedding manual jog and dual-lane command authoring."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links
        self.program = TwoLaneProgram(name="Untitled")
        self.storage = StorageManager()
        self.has_unsaved_changes = False

        self.kin_a = ArmKinematics(ArmKinematicParams(arm_name="arm_a"))
        self.kin_b = ArmKinematics(ArmKinematicParams(arm_name="arm_b"))

        self._build_ui()
        self._wire_signals()
        self._update_action_param_view()
        self._update_button_states()

    def _build_ui(self) -> None:
        # Root layout holding a QScrollArea so that page sliders smoothly appear if window is resized
        root_layout = QVBoxLayout(self)
        root_layout.setContentsMargins(0, 0, 0, 0)

        from app.ui.theme import configure_scroll_area

        self.scroll_area = QScrollArea(self)
        self.scroll_area.setWidgetResizable(True)
        configure_scroll_area(self.scroll_area)

        scroll_content = QWidget()
        scroll_content.setMinimumWidth(1000)
        self.main_layout = QVBoxLayout(scroll_content)
        self.main_layout.setContentsMargins(6, 6, 6, 6)
        self.main_layout.setSpacing(8)

        # 1. Top Bar: Arm Selection & Program Persistence
        top_bar = QHBoxLayout()
        top_bar.setSpacing(8)

        # Arm Selection Radios (Section 3.2: Dot selection)
        grp_arm_sel = QGroupBox("Active Arm")
        grp_arm_layout = QHBoxLayout(grp_arm_sel)
        grp_arm_layout.setContentsMargins(8, 2, 8, 2)
        self.radio_arm_a = QRadioButton("Arm A")
        self.radio_arm_b = QRadioButton("Arm B")
        self.radio_arm_a.setChecked(True)
        self.arm_btn_group = QButtonGroup(self)
        self.arm_btn_group.addButton(self.radio_arm_a)
        self.arm_btn_group.addButton(self.radio_arm_b)
        grp_arm_layout.addWidget(self.radio_arm_a)
        grp_arm_layout.addWidget(self.radio_arm_b)
        top_bar.addWidget(grp_arm_sel)

        # Program Persistence
        self.lbl_program_name = QLabel("Program: Untitled (Unsaved)")
        self.lbl_program_name.setStyleSheet("font-weight: 700; color: #63b3ed; font-size: 13px;")
        top_bar.addWidget(self.lbl_program_name)

        top_bar.addStretch()

        self.btn_load_program = QPushButton("Load Program")
        self.btn_save_program = QPushButton("Save")
        self.btn_save_as_program = QPushButton("Save As")
        top_bar.addWidget(self.btn_load_program)
        top_bar.addWidget(self.btn_save_program)
        top_bar.addWidget(self.btn_save_as_program)

        self.main_layout.addLayout(top_bar)

        # 2. Main Content Splitter (Left: Teach Controls & Table, Right: Embedded Jog)
        self.content_splitter = QSplitter(Qt.Horizontal)
        self.main_layout.addWidget(self.content_splitter)

        # Left Container: Command Table & Authoring Panels
        left_container = QWidget()
        left_layout = QVBoxLayout(left_container)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(6)

        # Authoring Controls Row: Add Point & Add Action side-by-side
        auth_row = QHBoxLayout()
        auth_row.setSpacing(8)

        # Panel 1: Add Point (Section 3.3 & 3.4)
        grp_point = QGroupBox("Add Point (Capture Live Arm Pose)")
        layout_point = QVBoxLayout(grp_point)
        layout_point.setSpacing(4)

        row_path = QHBoxLayout()
        row_path.addWidget(QLabel("Path Type:"))
        self.combo_path_type = QComboBox()
        self.combo_path_type.addItems([
            "Point to point",
            "Linear motion",
            "Circular path midpoint",
            "Circular path",
        ])
        row_path.addWidget(self.combo_path_type)
        layout_point.addLayout(row_path)

        # Speed modifier (Section 3.4)
        row_speed_radios = QHBoxLayout()
        row_speed_radios.setSpacing(8)
        self.radio_speed_custom = QRadioButton("Custom")
        self.radio_speed_specified = QRadioButton("Specified")
        self.radio_speed_custom.setChecked(True)
        self.speed_btn_group = QButtonGroup(self)
        self.speed_btn_group.addButton(self.radio_speed_custom)
        self.speed_btn_group.addButton(self.radio_speed_specified)
        row_speed_radios.addWidget(self.radio_speed_custom)
        row_speed_radios.addWidget(self.radio_speed_specified)
        row_speed_radios.addStretch()
        layout_point.addLayout(row_speed_radios)

        row_speed_val = QHBoxLayout()
        row_speed_val.setSpacing(6)
        row_speed_val.addWidget(QLabel("Speed:"))
        self.spin_point_speed = QDoubleSpinBox()
        self.spin_point_speed.setRange(1.0, 150.0)
        self.spin_point_speed.setValue(35.0)
        self.spin_point_speed.setSuffix(" deg/s")
        self.spin_point_speed.setMinimumWidth(110)
        row_speed_val.addWidget(self.spin_point_speed)
        row_speed_val.addStretch()
        layout_point.addLayout(row_speed_val)

        self.add_point_btn = QPushButton("Add Point")
        self.add_point_btn.setStyleSheet("background-color: #2b6cb0; font-weight: 700;")
        layout_point.addWidget(self.add_point_btn)
        auth_row.addWidget(grp_point)

        # Panel 2: Add Action (Section 3.5)
        grp_action = QGroupBox("Add Action")
        layout_action = QVBoxLayout(grp_action)
        layout_action.setSpacing(4)

        row_act_type = QHBoxLayout()
        row_act_type.addWidget(QLabel("Action:"))
        self.combo_action_type = QComboBox()
        self.combo_action_type.addItems([
            "Wait",
            "Wait for other arm",
            "Close gripper",
            "Open gripper",
        ])
        row_act_type.addWidget(self.combo_action_type)
        layout_action.addLayout(row_act_type)

        # Dynamic Parameters Stacked Widget
        self.stack_action_params = QStackedWidget()

        # Page 0: Wait
        p_wait = QWidget()
        l_wait = QHBoxLayout(p_wait)
        l_wait.setContentsMargins(0, 0, 0, 0)
        l_wait.addWidget(QLabel("Wait Duration:"))
        self.spin_wait_sec = QDoubleSpinBox()
        self.spin_wait_sec.setRange(0.1, 300.0)
        self.spin_wait_sec.setValue(1.0)
        self.spin_wait_sec.setSuffix(" s")
        l_wait.addWidget(self.spin_wait_sec)
        l_wait.addStretch()
        self.stack_action_params.addWidget(p_wait)

        # Page 1: Wait for Other Arm
        p_wait_arm = QWidget()
        l_wait_arm = QVBoxLayout(p_wait_arm)
        l_wait_arm.setContentsMargins(0, 0, 0, 0)
        l_wait_arm.setSpacing(2)
        row_wa1 = QHBoxLayout()
        row_wa1.addWidget(QLabel("Other Arm Cmd #:"))
        self.spin_target_cmd_num = QSpinBox()
        self.spin_target_cmd_num.setRange(1, 999)
        self.spin_target_cmd_num.setValue(1)
        row_wa1.addWidget(self.spin_target_cmd_num)
        l_wait_arm.addLayout(row_wa1)

        row_wa2 = QHBoxLayout()
        self.radio_wait_start = QRadioButton("Until Starts")
        self.radio_wait_finish = QRadioButton("Until Finished")
        self.radio_wait_finish.setChecked(True)
        self.wait_cond_group = QButtonGroup(self)
        self.wait_cond_group.addButton(self.radio_wait_start)
        self.wait_cond_group.addButton(self.radio_wait_finish)
        row_wa2.addWidget(self.radio_wait_start)
        row_wa2.addWidget(self.radio_wait_finish)
        l_wait_arm.addLayout(row_wa2)
        self.stack_action_params.addWidget(p_wait_arm)

        # Page 2: Close Gripper
        p_grip = QWidget()
        l_grip = QHBoxLayout(p_grip)
        l_grip.setContentsMargins(0, 0, 0, 0)
        l_grip.addWidget(QLabel("Closing Stroke:"))
        self.spin_gripper_mm = QDoubleSpinBox()
        self.spin_gripper_mm.setRange(0.0, 100.0)
        self.spin_gripper_mm.setValue(20.0)
        self.spin_gripper_mm.setSuffix(" mm")
        l_grip.addWidget(self.spin_gripper_mm)
        l_grip.addStretch()
        self.stack_action_params.addWidget(p_grip)

        # Page 3: Open Gripper
        p_open = QWidget()
        l_open = QHBoxLayout(p_open)
        l_open.setContentsMargins(0, 0, 0, 0)
        l_open.addWidget(QLabel("Opens gripper to full stroke"))
        self.stack_action_params.addWidget(p_open)

        layout_action.addWidget(self.stack_action_params)

        self.add_action_btn = QPushButton("Add Action")
        self.add_action_btn.setStyleSheet("background-color: #2b6cb0; font-weight: 700;")
        layout_action.addWidget(self.add_action_btn)
        auth_row.addWidget(grp_action)

        left_layout.addLayout(auth_row)

        # Command Operations Grid: 2-row grid for ample space, clear text, and zero clipping
        ops_grid = QGridLayout()
        ops_grid.setSpacing(6)
        self.btn_retake = QPushButton("Retake Point")
        self.btn_edit = QPushButton("Edit")
        self.btn_move_up = QPushButton("Move Up ▲")
        self.btn_move_down = QPushButton("Move Down ▼")
        self.btn_remove = QPushButton("Remove ✖")
        self.btn_clear_arm = QPushButton("Clear Arm")
        self.btn_clear_all = QPushButton("Clear All")

        for b in (self.btn_retake, self.btn_edit, self.btn_move_up, self.btn_move_down, self.btn_remove, self.btn_clear_arm, self.btn_clear_all):
            b.setMinimumHeight(28)
            b.setMinimumWidth(80)

        ops_grid.addWidget(self.btn_retake, 0, 0)
        ops_grid.addWidget(self.btn_edit, 0, 1)
        ops_grid.addWidget(self.btn_move_up, 0, 2)
        ops_grid.addWidget(self.btn_move_down, 0, 3)

        ops_grid.addWidget(self.btn_remove, 1, 0)
        ops_grid.addWidget(self.btn_clear_arm, 1, 1)
        ops_grid.addWidget(self.btn_clear_all, 1, 2, 1, 2)
        left_layout.addLayout(ops_grid)

        # Dual-Lane Command Table
        self.table_widget = CommandTableWidget(self)
        self.table_arm_a = self.table_widget.list_arm_a
        self.table_arm_b = self.table_widget.list_arm_b
        left_layout.addWidget(self.table_widget)

        self.content_splitter.addWidget(left_container)

        # Right Container: Embedded Jog Panel (Section 3.1)
        self.jog_panel = JogPanel(gate=self.gate, arm_links=self.arm_links, parent=self)
        self.content_splitter.addWidget(self.jog_panel)

        self.content_splitter.setStretchFactor(0, 3)
        self.content_splitter.setStretchFactor(1, 2)

        self.scroll_area.setWidget(scroll_content)
        root_layout.addWidget(self.scroll_area)

    def _wire_signals(self) -> None:
        self.add_point_btn.clicked.connect(self._on_add_point)
        self.add_action_btn.clicked.connect(self._on_add_action)
        self.combo_action_type.currentIndexChanged.connect(self._update_action_param_view)

        self.table_widget.selection_changed.connect(self._on_table_selection_changed)

        self.btn_retake.clicked.connect(self._on_retake_clicked)
        self.btn_edit.clicked.connect(self._on_edit_clicked)
        self.btn_move_up.clicked.connect(lambda: self._on_move_command(-1))
        self.btn_move_down.clicked.connect(lambda: self._on_move_command(1))
        self.btn_remove.clicked.connect(self._on_remove_clicked)
        self.btn_clear_arm.clicked.connect(self._on_clear_arm_clicked)
        self.btn_clear_all.clicked.connect(self._on_clear_all_clicked)

        self.btn_load_program.clicked.connect(self._on_load_program_clicked)
        self.btn_save_program.clicked.connect(self._on_save_program_clicked)
        self.btn_save_as_program.clicked.connect(self._on_save_as_clicked)

    def _update_action_param_view(self) -> None:
        idx = self.combo_action_type.currentIndex()
        self.stack_action_params.setCurrentIndex(idx)

    def _get_active_arm(self) -> str:
        return "arm_a" if self.radio_arm_a.isChecked() else "arm_b"

    def set_ros2_layout(self, ros2_visible: bool) -> None:
        """Adapts teach mode layout:
        If ROS2 visualization is shown: vertical orientation.
        If ROS2 visualization is hidden: wide horizontal orientation (manual jog right, commands left).
        """
        if ros2_visible:
            self.content_splitter.setOrientation(Qt.Vertical)
        else:
            self.content_splitter.setOrientation(Qt.Horizontal)

    def on_telemetry(self, arm_name: str, angles: list[float]) -> None:
        if hasattr(self, "jog_panel"):
            self.jog_panel.update_arm_telemetry(arm_name, angles)

    def _on_add_point(self) -> None:
        arm = self._get_active_arm()
        link = self.arm_links.get(arm)
        angles = list(getattr(link, "current_angles", [0.0] * 6))

        # Calculate Cartesian XYZ
        kin = self.kin_a if arm == "arm_a" else self.kin_b
        fk = kin.forward_kinematics(angles, frame="local")

        # Map path type
        path_text = self.combo_path_type.currentText()
        if path_text == "Point to point":
            path_type = MotionPathType.POINT_TO_POINT
        elif path_text == "Linear motion":
            path_type = MotionPathType.LINEAR
        elif path_text == "Circular path midpoint":
            path_type = MotionPathType.CIRCULAR_MIDPOINT
        else:
            path_type = MotionPathType.CIRCULAR

        speed_mode = SpeedMode.CUSTOM if self.radio_speed_custom.isChecked() else SpeedMode.SPECIFIED
        speed_val = self.spin_point_speed.value()

        cmd = ProgramCommand(
            action_type=CommandActionType.POINT,
            joint_angles_deg=angles,
            cartesian_xyz_mm=[fk.x, fk.y, fk.z],
            path_type=path_type,
            speed_mode=speed_mode,
            speed_deg_s=speed_val,
        )

        self.program.add_command(arm, cmd)
        self.has_unsaved_changes = True
        self.table_widget.load_program(self.program)
        self._update_button_states()

    def _on_add_action(self) -> None:
        arm = self._get_active_arm()
        action_name = self.combo_action_type.currentText()

        if action_name == "Wait":
            cmd = ProgramCommand(
                action_type=CommandActionType.WAIT,
                wait_seconds=self.spin_wait_sec.value(),
            )
        elif action_name == "Wait for other arm":
            target_num = self.spin_target_cmd_num.value()
            other_cmds = self.program.arm_b_commands if arm == "arm_a" else self.program.arm_a_commands
            target_id = other_cmds[target_num - 1].command_id if 0 < target_num <= len(other_cmds) else None
            cond = WaitCondition.ON_START if self.radio_wait_start.isChecked() else WaitCondition.ON_FINISH

            cmd = ProgramCommand(
                action_type=CommandActionType.WAIT_FOR_ARM,
                target_arm="arm_b" if arm == "arm_a" else "arm_a",
                target_command_id=target_id or "",
                target_condition=cond,
            )
        elif action_name == "Close gripper":
            cmd = ProgramCommand(
                action_type=CommandActionType.GRIPPER_CLOSE,
                gripper_distance_mm=self.spin_gripper_mm.value(),
            )
        else:  # Open gripper
            cmd = ProgramCommand(
                action_type=CommandActionType.GRIPPER_OPEN,
            )

        self.program.add_command(arm, cmd)
        self.has_unsaved_changes = True
        self.table_widget.load_program(self.program)
        self._update_button_states()

    def _on_table_selection_changed(self, arm_name: str, row: int) -> None:
        self._update_button_states()

    def _update_button_states(self) -> None:
        arm, row = self.table_widget.get_selected_arm_and_index()
        if arm is None or row is None:
            self.btn_retake.setEnabled(False)
            self.btn_edit.setEnabled(False)
            self.btn_move_up.setEnabled(False)
            self.btn_move_down.setEnabled(False)
            self.btn_remove.setEnabled(False)
            return

        cmds = self.program.arm_a_commands if arm == "arm_a" else self.program.arm_b_commands
        if 0 <= row < len(cmds):
            cmd = cmds[row]
            is_point = (cmd.action_type == CommandActionType.POINT)
            self.btn_retake.setEnabled(is_point)
            self.btn_edit.setEnabled(True)
            self.btn_move_up.setEnabled(row > 0)
            self.btn_move_down.setEnabled(row < len(cmds) - 1)
            self.btn_remove.setEnabled(True)

    def _on_retake_clicked(self) -> None:
        arm, row = self.table_widget.get_selected_arm_and_index()
        if arm is None or row is None:
            return

        # Prompt confirmation (Section 3.2)
        confirm = QMessageBox.question(
            self,
            "Confirm Retake",
            f"Are you sure you want to overwrite {arm.upper()} Command {row + 1} with current live arm angles?",
            QMessageBox.Yes | QMessageBox.No,
        )
        if confirm != QMessageBox.Yes:
            return

        link = self.arm_links.get(arm)
        angles = list(getattr(link, "current_angles", [0.0] * 6))
        kin = self.kin_a if arm == "arm_a" else self.kin_b
        fk = kin.forward_kinematics(angles, frame="local")

        self.program.retake_point(
            arm,
            row,
            new_angles=angles,
            cartesian_xyz=(fk.x, fk.y, fk.z),
        )
        self.has_unsaved_changes = True
        self.table_widget.refresh()

    def _on_edit_clicked(self) -> None:
        arm, row = self.table_widget.get_selected_arm_and_index()
        if arm is None or row is None:
            return

        cmds = self.program.arm_a_commands if arm == "arm_a" else self.program.arm_b_commands
        cmd = cmds[row]

        # Simple parameter modifier dialog
        from app.ui.dialogs.edit_command_dialog import EditCommandDialog
        dlg = EditCommandDialog(cmd, parent=self)
        if dlg.exec():
            self.has_unsaved_changes = True
            self.table_widget.refresh()

    def _on_move_command(self, delta: int) -> None:
        arm, row = self.table_widget.get_selected_arm_and_index()
        if arm is None or row is None:
            return
        target_idx = row + delta
        self.program.move_command(arm, row, target_idx)
        self.has_unsaved_changes = True
        self.table_widget.refresh()
        # Reselect moved row
        if arm == "arm_a":
            self.table_arm_a.setCurrentRow(target_idx)
        else:
            self.table_arm_b.setCurrentRow(target_idx)
        self._update_button_states()

    def _on_remove_clicked(self) -> None:
        arm, row = self.table_widget.get_selected_arm_and_index()
        if arm is None or row is None:
            return

        confirm = QMessageBox.question(
            self,
            "Confirm Remove",
            f"Are you sure you want to remove {arm.upper()} Command {row + 1}?",
            QMessageBox.Yes | QMessageBox.No,
        )
        if confirm == QMessageBox.Yes:
            self.program.remove_command(arm, row)
            self.has_unsaved_changes = True
            self.table_widget.refresh()
            self._update_button_states()

    def _on_clear_arm_clicked(self) -> None:
        arm = self._get_active_arm()
        confirm = QMessageBox.question(
            self,
            "Confirm Clear Arm",
            f"Are you sure you want to delete all commands in {arm.upper()}?",
            QMessageBox.Yes | QMessageBox.No,
        )
        if confirm == QMessageBox.Yes:
            self.program.clear_arm(arm)
            self.has_unsaved_changes = True
            self.table_widget.refresh()
            self._update_button_states()

    def _on_clear_all_clicked(self) -> None:
        confirm = QMessageBox.question(
            self,
            "Confirm Clear All",
            "Are you sure you want to delete ALL commands in both arms?",
            QMessageBox.Yes | QMessageBox.No,
        )
        if confirm == QMessageBox.Yes:
            self.program.clear_all()
            self.has_unsaved_changes = True
            self.table_widget.refresh()
            self._update_button_states()

    def _on_save_program_clicked(self) -> None:
        # Check deadlock first (Section 3.6)
        valid, cycle = ProgramValidator.check_deadlock(self.program)
        if not valid:
            from app.ui.dialogs.deadlock_dialog import DeadlockDialog
            DeadlockDialog(cycle, parent=self).exec()
            return

        if self.program.name == "Untitled":
            self._on_save_as_clicked()
        else:
            rec = ProgramRecord(
                name=self.program.name,
                description=self.program.description,
                lanes=self.program.to_dict()["lanes"],
            )
            self.storage.save_program(rec)
            self.has_unsaved_changes = False
            self.lbl_program_name.setText(f"Program: {self.program.name}")
            QMessageBox.information(self, "Saved", f"Program '{self.program.name}' saved successfully.")

    def _on_save_as_clicked(self) -> None:
        from app.ui.dialogs.save_program_dialog import SaveProgramDialog
        dlg = SaveProgramDialog(existing_name=self.program.name, storage=self.storage, parent=self)
        if dlg.exec():
            new_name = dlg.get_name()
            self.program.name = new_name
            rec = ProgramRecord(
                name=new_name,
                description=self.program.description,
                lanes=self.program.to_dict()["lanes"],
            )
            self.storage.save_program(rec)
            self.has_unsaved_changes = False
            self.lbl_program_name.setText(f"Program: {new_name}")
            QMessageBox.information(self, "Saved As", f"Program saved as '{new_name}'.")

    def _on_load_program_clicked(self) -> None:
        if self.has_unsaved_changes:
            warn = QMessageBox.warning(
                self,
                "Unsaved Changes",
                "You have unsaved changes. Loading another program will discard them. Continue?",
                QMessageBox.Yes | QMessageBox.No,
            )
            if warn != QMessageBox.Yes:
                return

        from app.ui.dialogs.load_program_dialog import LoadProgramDialog
        dlg = LoadProgramDialog(storage=self.storage, parent=self)
        if dlg.exec():
            prog_name = dlg.get_selected_program()
            if prog_name:
                rec = self.storage.load_program(prog_name)
                if rec:
                    data = {"name": rec.name, "description": rec.description, "lanes": rec.lanes}
                    self.program = TwoLaneProgram.from_dict(data)
                    self.table_widget.load_program(self.program)
                    self.has_unsaved_changes = False
                    self.lbl_program_name.setText(f"Program: {prog_name}")
                    self._update_button_states()

    def set_twin_view_visible(self, visible: bool) -> None:
        """Adapts layout based on ROS2 visualization toggle (Section 3.1)."""
        if visible:
            self.content_splitter.setOrientation(Qt.Vertical)
        else:
            self.content_splitter.setOrientation(Qt.Horizontal)
