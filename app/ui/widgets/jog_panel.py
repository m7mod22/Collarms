"""Direct Manual Jog Widget for Dual Robotic Arms.

Implements Section 2 of UI Specification:
- Joint Control:
  - 6 spacious card-style containers (one per joint) with distinct visual separation.
  - Increment/decrement (+/-) buttons with step angle modifier without clipped text.
  - Prominent, high-visibility live joint angle badge ("Cur: 0.0°").
  - Target angle input box with "Go to" confirmation button.
  - Full bidirectional sync: when moving via buttons, sliders track smoothly.
- Cartesian Jog:
  - End Effector X, Y, Z (and Rx, Ry, Rz) hold/step buttons with uncluttered styling.
  - Step multiplier and speed modifier.
  - Always-visible live X, Y, Z position readouts.
- Control Types (Collaboration):
  - Independent toggles per arm (e.g. "Symmetric Movement").
- Reusable:
  - Used directly in Mode 2 (Manual Jog).
  - Embedded inside Mode 3 (Teach Mode).
"""

from __future__ import annotations

import logging
from typing import Dict, List, Optional

from PySide6.QtCore import QTimer, Qt, Signal, Slot
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QSlider,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.kinematics import ArmKinematicParams, ArmKinematics, cartesian_jog, default_ready_angles
from app.core.protocol import ArmState, GripperCommand, MoveJointsCommand
from app.core.storage import get_storage

logger = logging.getLogger(__name__)

JOINT_NAMES = [
    "J1 (Base)",
    "J2 (Shoulder)",
    "J3 (Elbow)",
    "J4 (Wrist 1)",
    "J5 (Wrist 2)",
    "J6 (Wrist 3)",
]


class ArmJogWidget(QWidget):
    """Controls for a single robotic arm: Joint Jog, Cartesian Jog, and Collaboration."""

    joint_angle_commanded = Signal(str, list)  # (arm_name, angles)

    def __init__(
        self,
        arm_name: str,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.arm_name = arm_name
        self.other_arm = "arm_b" if arm_name == "arm_a" else "arm_a"
        self.gate = gate
        self.arm_links = arm_links
        self.kinematics = ArmKinematics(ArmKinematicParams(arm_name=arm_name))
        self.current_angles: List[float] = [0.0] * 6
        self._active_dragging_joint: Optional[int] = None
        self._danger_confirmed_for_drag: bool = False
        self._collision_warned_for_drag: bool = False
        self._last_accepted_drag_angle: Optional[float] = None
        self._danger_popup_interrupted_drag: bool = False
        self._pending_collision_notice_dist: Optional[float] = None
        self._normal_drag_origin_angle: Optional[float] = None

        from app.ui.theme import apply_dark_palette
        apply_dark_palette(self)
        self.setAutoFillBackground(True)

        self._build_ui()

    def _build_ui(self) -> None:
        self.setMinimumWidth(380)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(10)

        # 1. Joint Control Group
        grp_joints = QGroupBox(f"{self.arm_name.upper()} — Joint Control")
        layout_joints = QVBoxLayout(grp_joints)
        layout_joints.setContentsMargins(8, 12, 8, 8)
        layout_joints.setSpacing(8)

        # Quick Home Arm Button row (Expert/Safe mode moved to Options -> Safety Options)
        mode_row = QHBoxLayout()
        mode_row.setContentsMargins(4, 0, 4, 4)
        mode_row.addStretch()

        self.btn_home_arm = QPushButton(f"🏠 Home {self.arm_name.upper()}")
        self.btn_home_arm.setToolTip(f"Move all joints of {self.arm_name.upper()} to folded home posture")
        self.btn_home_arm.setStyleSheet("""
            QPushButton {
                background-color: #2b6cb0;
                color: #ffffff;
                border: 1px solid #3182ce;
                border-radius: 4px;
                font-size: 11px;
                font-weight: 700;
                padding: 3px 10px;
                outline: none;
            }
            QPushButton:hover {
                background-color: #3182ce;
                border-color: #63b3ed;
            }
            QPushButton:pressed {
                background-color: #1a365d;
            }
        """)
        self.btn_home_arm.clicked.connect(self._on_home_arm_clicked)
        mode_row.addWidget(self.btn_home_arm)
        layout_joints.addLayout(mode_row)

        # Arm Overall Jog Speed Control Row
        speed_row = QHBoxLayout()
        speed_row.setContentsMargins(4, 2, 4, 6)
        speed_row.setSpacing(8)

        lbl_speed = QLabel("Arm Jog Speed:")
        lbl_speed.setStyleSheet("font-weight: 700; color: #a0aec0; font-size: 11px;")
        speed_row.addWidget(lbl_speed)

        self.slider_speed = QSlider(Qt.Horizontal)
        self.slider_speed.setRange(1, 100)
        self.slider_speed.setValue(25)  # Safe default 25%
        self.slider_speed.setToolTip("Overall speed limit for all manual jog moves (sliders, cartesian, goto, step)")
        self.slider_speed.setStyleSheet("""
            QSlider {
                background: transparent;
                outline: none;
                border: none;
            }
            QSlider::groove:horizontal {
                height: 6px;
                background: #232a3b;
                border-radius: 3px;
            }
            QSlider::sub-page:horizontal {
                background: #38a169;
                border-radius: 3px;
            }
            QSlider::handle:horizontal {
                background: #68d391;
                border: 1px solid #9ae6b4;
                width: 14px;
                margin-top: -4px;
                margin-bottom: -4px;
                border-radius: 7px;
            }
            QSlider::handle:horizontal:hover {
                background: #9ae6b4;
            }
        """)
        speed_row.addWidget(self.slider_speed, 1)

        self.spin_speed = QDoubleSpinBox()
        self.spin_speed.setRange(1.0, 100.0)
        self.spin_speed.setValue(25.0)
        self.spin_speed.setSuffix("%")
        self.spin_speed.setFixedWidth(64)
        self.spin_speed.setStyleSheet("""
            QDoubleSpinBox {
                background-color: #1a202c;
                color: #68d391;
                border: 1px solid #2f855a;
                border-radius: 4px;
                padding: 1px 2px;
                font-weight: 700;
                font-size: 11px;
            }
        """)
        speed_row.addWidget(self.spin_speed)

        self.slider_speed.valueChanged.connect(lambda v: self.spin_speed.setValue(float(v)))
        self.spin_speed.valueChanged.connect(lambda v: self.slider_speed.setValue(int(round(v))))
        layout_joints.addLayout(speed_row)

        self._drag_timer = QTimer(self)
        self._drag_timer.setInterval(40)  # 25 Hz throttling for live dragging
        self._drag_timer.setSingleShot(True)
        self._drag_timer.timeout.connect(self._flush_expert_drag)
        self._pending_drag_joint: Optional[int] = None
        self._pending_drag_val: Optional[float] = None

        self.joint_sliders: List[QSlider] = []
        self.joint_val_labels: List[QLabel] = []
        self.joint_step_spinboxes: List[QDoubleSpinBox] = []
        self.joint_minus_buttons: List[QPushButton] = []
        self.joint_plus_buttons: List[QPushButton] = []
        self.joint_goto_inputs: List[QDoubleSpinBox] = []
        self.joint_goto_buttons: List[QPushButton] = []

        for i in range(1, 7):
            # Dedicated Card Frame for each joint
            card = QFrame()
            card.setObjectName(f"joint_card_{i}")
            card.setStyleSheet(f"""
                QFrame#joint_card_{i} {{
                    background-color: #151822;
                    border: 1px solid #283042;
                    border-radius: 8px;
                }}
                QFrame#joint_card_{i} QLabel {{
                    background: transparent;
                }}
            """)
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(10, 8, 10, 8)
            card_layout.setSpacing(4)

            # Row 1: Header (Joint Name, Current Angle Badge, Limit Range)
            header_row = QHBoxLayout()
            header_row.setContentsMargins(0, 0, 0, 0)
            header_row.setSpacing(6)

            lbl_name = QLabel(f"<b>{JOINT_NAMES[i-1]}</b>")
            lbl_name.setStyleSheet("color: #63b3ed; font-size: 12px;")
            header_row.addWidget(lbl_name)

            header_row.addStretch()

            # High-Visibility Current Angle Badge
            val_lbl = QLabel("Cur: 0.0°")
            val_lbl.setMinimumWidth(82)
            val_lbl.setAlignment(Qt.AlignCenter)
            val_lbl.setStyleSheet("""
                background-color: #0b1728;
                color: #38bdf8;
                border: 1px solid #0284c7;
                border-radius: 4px;
                padding: 2px 8px;
                font-weight: 700;
                font-family: 'DejaVu Sans Mono', 'Consolas', monospace;
                font-size: 11px;
            """)
            self.joint_val_labels.append(val_lbl)
            header_row.addWidget(val_lbl)

            lo_deg, hi_deg = self.gate.get_joint_limits(self.arm_name)[i - 1]
            lbl_limits = QLabel(f"[{int(round(lo_deg))}°, {int(round(hi_deg)):+d}°]")
            lbl_limits.setStyleSheet("color: #4a5568; font-size: 10px; margin-left: 2px;")
            header_row.addWidget(lbl_limits)

            card_layout.addLayout(header_row)

            # Row 2: Full-Width Slider
            slider = QSlider(Qt.Horizontal)
            slider.setRange(int(round(lo_deg)), int(round(hi_deg)))
            slider.setValue(0)
            slider.setStyleSheet("""
                QSlider {
                    background: transparent;
                    outline: none;
                    border: none;
                }
                QSlider::groove:horizontal {
                    height: 6px;
                    background: #232a3b;
                    border-radius: 3px;
                }
                QSlider::sub-page:horizontal {
                    background: #3182ce;
                    border-radius: 3px;
                }
                QSlider::handle:horizontal {
                    background: #63b3ed;
                    border: 1px solid #90cdf4;
                    width: 14px;
                    margin-top: -4px;
                    margin-bottom: -4px;
                    border-radius: 7px;
                }
                QSlider::handle:horizontal:hover {
                    background: #90cdf4;
                }
            """)
            self.joint_sliders.append(slider)
            card_layout.addWidget(slider)

            # Row 3: Action Controls (Step & Go To separated cleanly)
            ctrl_row = QHBoxLayout()
            ctrl_row.setContentsMargins(0, 2, 0, 0)
            ctrl_row.setSpacing(6)

            # Step Nudge Cluster
            lbl_step = QLabel("Step:")
            lbl_step.setStyleSheet("color: #a0aec0; font-size: 11px;")
            ctrl_row.addWidget(lbl_step)

            btn_minus = QPushButton("−")  # Unicode minus \u2212
            btn_minus.setToolTip(f"Nudge {JOINT_NAMES[i-1]} backward by step")
            btn_minus.setFixedSize(28, 24)
            btn_minus.setStyleSheet("""
                QPushButton {
                    background-color: #232a3b;
                    color: #e2e8f0;
                    border: 1px solid #3d4a66;
                    border-radius: 4px;
                    font-size: 14px;
                    font-weight: bold;
                    padding: 0px;
                    outline: none;
                }
                QPushButton:hover {
                    background-color: #3182ce;
                    border-color: #63b3ed;
                    color: #ffffff;
                }
                QPushButton:pressed {
                    background-color: #1a365d;
                }
            """)
            btn_minus.clicked.connect(lambda _, j=i: self._step_joint(j, -1))
            self.joint_minus_buttons.append(btn_minus)
            ctrl_row.addWidget(btn_minus)

            btn_plus = QPushButton("+")
            btn_plus.setToolTip(f"Nudge {JOINT_NAMES[i-1]} forward by step")
            btn_plus.setFixedSize(28, 24)
            btn_plus.setStyleSheet("""
                QPushButton {
                    background-color: #232a3b;
                    color: #e2e8f0;
                    border: 1px solid #3d4a66;
                    border-radius: 4px;
                    font-size: 14px;
                    font-weight: bold;
                    padding: 0px;
                    outline: none;
                }
                QPushButton:hover {
                    background-color: #3182ce;
                    border-color: #63b3ed;
                    color: #ffffff;
                }
                QPushButton:pressed {
                    background-color: #1a365d;
                }
            """)
            btn_plus.clicked.connect(lambda _, j=i: self._step_joint(j, 1))
            self.joint_plus_buttons.append(btn_plus)
            ctrl_row.addWidget(btn_plus)

            step_spin = QDoubleSpinBox()
            step_spin.setRange(0.1, 90.0)
            step_spin.setValue(5.0)
            step_spin.setSuffix("°")
            step_spin.setPrefix("±")
            step_spin.setFixedWidth(64)
            step_spin.setStyleSheet("""
                QDoubleSpinBox {
                    background-color: #1a202c;
                    color: #f7fafc;
                    border: 1px solid #3d4a66;
                    border-radius: 4px;
                    padding: 1px 2px;
                    font-size: 11px;
                }
            """)
            self.joint_step_spinboxes.append(step_spin)
            ctrl_row.addWidget(step_spin)

            ctrl_row.addSpacing(4)
            divider = QFrame()
            divider.setFrameShape(QFrame.VLine)
            divider.setStyleSheet("color: #2d3748; max-width: 1px; min-height: 16px;")
            ctrl_row.addWidget(divider)
            ctrl_row.addSpacing(4)

            # Target / Go To Cluster
            lbl_target = QLabel("Target:")
            lbl_target.setStyleSheet("color: #a0aec0; font-size: 11px;")
            ctrl_row.addWidget(lbl_target)

            goto_input = QDoubleSpinBox()
            lo_deg, hi_deg = self.gate.get_joint_limits(self.arm_name)[i - 1]
            goto_input.setRange(lo_deg, hi_deg)
            goto_input.setValue(0.0)
            goto_input.setSuffix("°")
            goto_input.setFixedWidth(68)
            goto_input.setStyleSheet("""
                QDoubleSpinBox {
                    background-color: #1a202c;
                    color: #f7fafc;
                    border: 1px solid #3d4a66;
                    border-radius: 4px;
                    padding: 1px 2px;
                    font-size: 11px;
                }
            """)
            self.joint_goto_inputs.append(goto_input)
            ctrl_row.addWidget(goto_input)

            btn_goto = QPushButton("Go to")
            btn_goto.setToolTip(f"Move {JOINT_NAMES[i-1]} to specified target angle")
            btn_goto.setMinimumWidth(56)
            btn_goto.setFixedHeight(24)
            btn_goto.setStyleSheet("""
                QPushButton {
                    background-color: #2b6cb0;
                    color: #ffffff;
                    border: 1px solid #3182ce;
                    border-radius: 4px;
                    font-size: 11px;
                    font-weight: 700;
                    padding: 2px 8px;
                    outline: none;
                }
                QPushButton:hover {
                    background-color: #3182ce;
                    border-color: #63b3ed;
                }
                QPushButton:pressed {
                    background-color: #1a365d;
                }
            """)
            btn_goto.clicked.connect(lambda _, j=i: self._goto_joint(j))
            self.joint_goto_buttons.append(btn_goto)
            ctrl_row.addWidget(btn_goto)

            ctrl_row.addStretch()
            card_layout.addLayout(ctrl_row)

            layout_joints.addWidget(card)

            # Connect slider events for both Safe and Expert Modes
            slider.sliderPressed.connect(lambda j=i: self._on_slider_pressed(j))
            slider.sliderReleased.connect(lambda j=i: self._on_slider_released(j))
            slider.valueChanged.connect(lambda val, j=i: self._on_slider_value_changed(j, val))

        layout.addWidget(grp_joints)

        # 2. Cartesian Jog Group
        grp_cartesian = QGroupBox(f"{self.arm_name.upper()} — Cartesian Jog (End Effector)")
        layout_cart = QVBoxLayout(grp_cartesian)
        layout_cart.setContentsMargins(8, 12, 8, 8)
        layout_cart.setSpacing(6)

        # Coordinates Readout Row
        pos_row = QHBoxLayout()
        pos_row.setSpacing(12)
        self.lbl_x = QLabel("X: 0.0 mm")
        self.lbl_y = QLabel("Y: 0.0 mm")
        self.lbl_z = QLabel("Z: 0.0 mm")
        for lbl_pos in (self.lbl_x, self.lbl_y, self.lbl_z):
            lbl_pos.setMinimumWidth(85)
            lbl_pos.setStyleSheet("font-weight: 700; color: #48bb78; font-family: monospace; font-size: 12px;")
            pos_row.addWidget(lbl_pos)
        pos_row.addStretch()
        layout_cart.addLayout(pos_row)

        # Cartesian Jog Buttons Grid (X, Y, Z, Rx, Ry, Rz)
        cart_grid = QGridLayout()
        cart_grid.setSpacing(6)

        cart_btn_style = """
            QPushButton {
                background-color: #232a3b;
                color: #e2e8f0;
                border: 1px solid #3d4a66;
                border-radius: 4px;
                font-size: 11px;
                font-weight: 700;
                padding: 2px 4px;
                outline: none;
            }
            QPushButton:hover {
                background-color: #3182ce;
                border-color: #63b3ed;
                color: #ffffff;
            }
            QPushButton:pressed {
                background-color: #1a365d;
            }
        """

        # X Jog
        cart_grid.addWidget(QLabel("X:"), 0, 0)
        self.btn_x_minus = QPushButton("− X")
        self.btn_x_plus = QPushButton("+ X")
        self.btn_x_minus.setStyleSheet(cart_btn_style)
        self.btn_x_plus.setStyleSheet(cart_btn_style)
        self.btn_x_minus.clicked.connect(lambda: self._step_cartesian("x", -1))
        self.btn_x_plus.clicked.connect(lambda: self._step_cartesian("x", 1))
        cart_grid.addWidget(self.btn_x_minus, 0, 1)
        cart_grid.addWidget(self.btn_x_plus, 0, 2)

        # Y Jog
        cart_grid.addWidget(QLabel("Y:"), 0, 3)
        self.btn_y_minus = QPushButton("− Y")
        self.btn_y_plus = QPushButton("+ Y")
        self.btn_y_minus.setStyleSheet(cart_btn_style)
        self.btn_y_plus.setStyleSheet(cart_btn_style)
        self.btn_y_minus.clicked.connect(lambda: self._step_cartesian("y", -1))
        self.btn_y_plus.clicked.connect(lambda: self._step_cartesian("y", 1))
        cart_grid.addWidget(self.btn_y_minus, 0, 4)
        cart_grid.addWidget(self.btn_y_plus, 0, 5)

        # Z Jog
        cart_grid.addWidget(QLabel("Z:"), 1, 0)
        self.btn_z_minus = QPushButton("− Z")
        self.btn_z_plus = QPushButton("+ Z")
        self.btn_z_minus.setStyleSheet(cart_btn_style)
        self.btn_z_plus.setStyleSheet(cart_btn_style)
        self.btn_z_minus.clicked.connect(lambda: self._step_cartesian("z", -1))
        self.btn_z_plus.clicked.connect(lambda: self._step_cartesian("z", 1))
        cart_grid.addWidget(self.btn_z_minus, 1, 1)
        cart_grid.addWidget(self.btn_z_plus, 1, 2)

        # Orientation Jog (Rx, Ry, Rz)
        cart_grid.addWidget(QLabel("Rx:"), 1, 3)
        self.btn_rx_minus = QPushButton("− Rx")
        self.btn_rx_plus = QPushButton("+ Rx")
        self.btn_rx_minus.setStyleSheet(cart_btn_style)
        self.btn_rx_plus.setStyleSheet(cart_btn_style)
        self.btn_rx_minus.clicked.connect(lambda: self._step_cartesian("rx", -1))
        self.btn_rx_plus.clicked.connect(lambda: self._step_cartesian("rx", 1))
        cart_grid.addWidget(self.btn_rx_minus, 1, 4)
        cart_grid.addWidget(self.btn_rx_plus, 1, 5)

        for btn in (self.btn_x_minus, self.btn_x_plus, self.btn_y_minus, self.btn_y_plus,
                    self.btn_z_minus, self.btn_z_plus, self.btn_rx_minus, self.btn_rx_plus):
            btn.setMinimumHeight(26)
            btn.setMinimumWidth(48)

        layout_cart.addLayout(cart_grid)

        # Cartesian Modifiers Row
        mod_row = QHBoxLayout()
        mod_row.setSpacing(8)
        mod_row.addWidget(QLabel("Step:"))
        self.spin_cart_step = QDoubleSpinBox()
        self.spin_cart_step.setRange(0.5, 50.0)
        self.spin_cart_step.setValue(5.0)
        self.spin_cart_step.setSuffix(" mm")
        self.spin_cart_step.setMinimumWidth(80)
        mod_row.addWidget(self.spin_cart_step)

        mod_row.addWidget(QLabel("Speed:"))
        self.spin_cart_speed = QDoubleSpinBox()
        self.spin_cart_speed.setRange(5.0, 200.0)
        self.spin_cart_speed.setValue(30.0)
        self.spin_cart_speed.setSuffix(" mm/s")
        self.spin_cart_speed.setMinimumWidth(90)
        mod_row.addWidget(self.spin_cart_speed)
        mod_row.addStretch()

        layout_cart.addLayout(mod_row)
        layout.addWidget(grp_cartesian)

        # 3. Gripper Control Group
        grp_gripper = QGroupBox(f"{self.arm_name.upper()} — Gripper Control")
        layout_grip = QHBoxLayout(grp_gripper)
        layout_grip.setContentsMargins(8, 12, 8, 8)
        layout_grip.setSpacing(8)

        self.btn_close_gripper = QPushButton("Close Gripper")
        self.btn_close_gripper.setToolTip("Close gripper to the configured YAML closing percentage")
        self.btn_close_gripper.setMinimumHeight(26)
        self.btn_close_gripper.setStyleSheet("""
            QPushButton {
                background-color: #2b6cb0;
                color: #ffffff;
                border: 1px solid #3182ce;
                border-radius: 4px;
                font-size: 11px;
                font-weight: 700;
                padding: 3px 10px;
                outline: none;
            }
            QPushButton:hover {
                background-color: #3182ce;
                border-color: #63b3ed;
            }
            QPushButton:pressed {
                background-color: #1a365d;
            }
        """)
        self.btn_close_gripper.clicked.connect(self._on_close_gripper_clicked)
        layout_grip.addWidget(self.btn_close_gripper)

        lbl_grip_pct = QLabel("Close %:")
        lbl_grip_pct.setStyleSheet("color: #a0aec0; font-size: 11px; font-weight: 600;")
        layout_grip.addWidget(lbl_grip_pct)

        self.spin_gripper_close_pct = QSpinBox()
        self.spin_gripper_close_pct.setRange(0, 100)
        self.spin_gripper_close_pct.setSuffix("%")
        self.spin_gripper_close_pct.setFixedWidth(68)
        self.spin_gripper_close_pct.setToolTip("Target gripper position when closing (stored in arms.yaml)")
        self.spin_gripper_close_pct.setValue(self._load_gripper_close_pct())
        self.spin_gripper_close_pct.valueChanged.connect(self._on_gripper_close_pct_changed)
        layout_grip.addWidget(self.spin_gripper_close_pct)

        self.btn_open_gripper = QPushButton("Open (100%)")
        self.btn_open_gripper.setToolTip("Fully open gripper to 100%")
        self.btn_open_gripper.setMinimumHeight(26)
        self.btn_open_gripper.clicked.connect(self._on_open_gripper_clicked)
        layout_grip.addWidget(self.btn_open_gripper)

        self.lbl_gripper_pos = QLabel("100%")
        self.lbl_gripper_pos.setStyleSheet(
            "background-color: #1a202c; color: #68d391; border: 1px solid #2d3748; "
            "border-radius: 4px; padding: 2px 8px; font-family: monospace; font-weight: 700; font-size: 11px;"
        )
        layout_grip.addWidget(self.lbl_gripper_pos)
        layout_grip.addStretch()

        layout.addWidget(grp_gripper)

        # 4. Control Types (Collaboration) Group
        grp_control = QGroupBox(f"{self.arm_name.upper()} — Collaboration Modes")
        layout_ctrl = QHBoxLayout(grp_control)

        self.btn_symmetric = QPushButton("Symmetric Movement")
        self.btn_symmetric.setCheckable(True)
        self.btn_symmetric.setStyleSheet("padding: 6px 12px; font-weight: 600;")
        self.btn_symmetric.toggled.connect(self._on_symmetric_toggled)
        layout_ctrl.addWidget(self.btn_symmetric)
        layout_ctrl.addStretch()

        layout.addWidget(grp_control)

    # --------------------------------------------------------------------------
    # Jog Motion Handlers
    # --------------------------------------------------------------------------

    def _get_current_angles(self) -> List[float]:
        if hasattr(self, "current_angles") and self.current_angles:
            return list(self.current_angles)
        link = self.arm_links.get(self.arm_name)
        if link and hasattr(link, "current_angles"):
            return list(link.current_angles)
        return [0.0] * 6

    def _get_effective_target_angles(self) -> List[float]:
        """Return effective 6-joint angles, preserving active in-flight targets for moving joints."""
        angles = list(self._get_current_angles())
        while len(angles) < 6:
            angles.append(0.0)
        link = self.arm_links.get(self.arm_name)
        if link is not None and link.is_connected and getattr(link, "state", None) in (ArmState.MOVING, ArmState.HOMING):
            active = getattr(link, "target_angles", None)
            if active and len(active) >= 6:
                return list(active[:6])
        return angles[:6]

    def _load_gripper_close_pct(self) -> int:
        """Load per-arm gripper close_target_pct from arms.yaml (default 15%)."""
        try:
            cfg = get_storage().load_config()
            grip_cfg = cfg.get("arms", {}).get(self.arm_name, {}).get("gripper", {})
            if isinstance(grip_cfg, dict) and "close_target_pct" in grip_cfg:
                return max(0, min(100, int(grip_cfg["close_target_pct"])))
        except Exception as exc:
            logger.debug(f"Could not read gripper close_target_pct for {self.arm_name}: {exc}")
        return 15

    def _on_gripper_close_pct_changed(self, value: int) -> None:
        """Persist updated close_target_pct to arms.yaml when changed in UI."""
        pct = max(0, min(100, int(value)))
        try:
            storage = get_storage()
            cfg = storage.load_config()
            if isinstance(cfg, dict):
                arms_cfg = cfg.setdefault("arms", {})
                arm_cfg = arms_cfg.setdefault(self.arm_name, {})
                grip_cfg = arm_cfg.setdefault("gripper", {})
                if isinstance(grip_cfg, dict):
                    grip_cfg["close_target_pct"] = pct
                    storage.save_config(cfg)
        except Exception as exc:
            logger.debug(f"Could not save gripper close_target_pct for {self.arm_name}: {exc}")

    def _dispatch_gripper_position(self, pct: int) -> None:
        clamped = max(0, min(100, int(pct)))
        accepted, _ = self.gate.submit_command(self.arm_name, GripperCommand(position=clamped))
        if accepted and hasattr(self, "lbl_gripper_pos"):
            self.lbl_gripper_pos.setText(f"{clamped}%")

    def _on_close_gripper_clicked(self) -> None:
        pct = self.spin_gripper_close_pct.value() if hasattr(self, "spin_gripper_close_pct") else 15
        self._dispatch_gripper_position(pct)

    def _on_open_gripper_clicked(self) -> None:
        self._dispatch_gripper_position(100)

    def _on_home_arm_clicked(self) -> None:
        """Home all joints of this arm to 0.0° at the chosen arm jog speed."""
        self._active_dragging_joint = None
        self._pending_drag_joint = None
        self._pending_drag_val = None
        self._normal_drag_origin_angle = None
        speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
        accepted, _ = self.gate.home_arm(self.arm_name, joint_id=0, speed_pct=speed_val)
        link = self.arm_links.get(self.arm_name)
        if not accepted or (link and not link.is_connected):
            self.update_telemetry(default_ready_angles(self.arm_name))

    def _step_joint(self, joint_id: int, direction: int) -> None:
        """Nudge joint by step increment and immediately update slider and Cur badge (Target input box is untouched)."""
        idx = joint_id - 1
        step_deg = self.joint_step_spinboxes[idx].value() * direction
        current_deg = self.current_angles[idx] if hasattr(self, "current_angles") else self._get_current_angles()[idx]
        lo_deg, hi_deg = self.gate.get_joint_limits(self.arm_name)[idx]
        target_deg = max(lo_deg, min(hi_deg, current_deg + step_deg))

        prev_angle = current_deg
        angles = self._get_effective_target_angles()
        angles[idx] = target_deg

        speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
        cmd = MoveJointsCommand(
            joint_angles_deg=angles,
            targets_dict={joint_id: target_deg},
            speed_pct=speed_val,
            speed_deg_s=speed_val * 1.5,
            quiet=False,
        )
        if not self._submit_guarded_move(cmd, angles):
            self.joint_sliders[idx].blockSignals(True)
            self.joint_sliders[idx].setValue(int(round(prev_angle)))
            self.joint_sliders[idx].blockSignals(False)
            self.joint_val_labels[idx].setText(f"Cur: {prev_angle:.1f}°")
            return

        # Immediately update slider to match target
        self.joint_sliders[idx].blockSignals(True)
        self.joint_sliders[idx].setValue(int(round(target_deg)))
        self.joint_sliders[idx].blockSignals(False)

        # Update Current Angle badge
        self.joint_val_labels[idx].setText(f"Cur: {target_deg:.1f}°")

        # Update local angles
        self.current_angles[idx] = target_deg

        # Update Cartesian XYZ
        fk = self.kinematics.forward_kinematics(angles, frame="local")
        self.lbl_x.setText(f"X: {fk.x:.1f} mm")
        self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
        self.lbl_z.setText(f"Z: {fk.z:.1f} mm")

        self.joint_angle_commanded.emit(self.arm_name, angles)

    def _goto_joint(self, joint_id: int) -> None:
        """Move joint directly to user-entered target angle, updating Current Angle badge and slider."""
        idx = joint_id - 1
        target_deg = self.joint_goto_inputs[idx].value()
        prev_angle = self.current_angles[idx]
        angles = self._get_effective_target_angles()
        angles[idx] = target_deg

        speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
        cmd = MoveJointsCommand(
            joint_angles_deg=angles,
            targets_dict={joint_id: target_deg},
            speed_pct=speed_val,
            speed_deg_s=speed_val * 1.5,
            quiet=False,
        )
        if not self._submit_guarded_move(cmd, angles):
            self.joint_sliders[idx].blockSignals(True)
            self.joint_sliders[idx].setValue(int(round(prev_angle)))
            self.joint_sliders[idx].blockSignals(False)
            self.joint_val_labels[idx].setText(f"Cur: {prev_angle:.1f}°")
            return

        # Immediately update slider to match target
        self.joint_sliders[idx].blockSignals(True)
        self.joint_sliders[idx].setValue(int(round(target_deg)))
        self.joint_sliders[idx].blockSignals(False)

        # Update Current Angle badge
        self.joint_val_labels[idx].setText(f"Cur: {target_deg:.1f}°")

        self.current_angles[idx] = target_deg

        # Update Cartesian XYZ
        fk = self.kinematics.forward_kinematics(angles, frame="local")
        self.lbl_x.setText(f"X: {fk.x:.1f} mm")
        self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
        self.lbl_z.setText(f"Z: {fk.z:.1f} mm")

        self.joint_angle_commanded.emit(self.arm_name, angles)

    def _release_active_slider_drag(self) -> None:
        """Force-releases any active QSlider mouse grab/pressed state before opening modal popups."""
        self._drag_timer.stop()
        self._active_dragging_joint = None
        self._pending_drag_joint = None
        self._pending_drag_val = None
        self._pending_collision_notice_dist = None
        from PySide6.QtCore import QEvent, QPointF
        from PySide6.QtGui import QMouseEvent
        from PySide6.QtWidgets import QApplication

        for slider in self.joint_sliders:
            if slider.isSliderDown() or slider.mouseGrabber() is slider:
                slider.setSliderDown(False)
                pos = QPointF(slider.rect().center())
                global_pos = QPointF(slider.mapToGlobal(slider.rect().center()))
                release_ev = QMouseEvent(
                    QEvent.Type.MouseButtonRelease,
                    pos,
                    global_pos,
                    Qt.MouseButton.LeftButton,
                    Qt.MouseButton.NoButton,
                    Qt.KeyboardModifier.NoModifier,
                )
                slider.blockSignals(True)
                try:
                    QApplication.sendEvent(slider, release_ev)
                finally:
                    slider.blockSignals(False)
                slider.releaseMouse()

    def _clamp_viable_joint_angle(
        self, joint_id: int, target_val: int, anchor_val: float
    ) -> Tuple[int, bool, Optional[object], float]:
        """Clamps target_val to the farthest non-STOP angle (max Danger Zone edge) between anchor_val and target_val."""
        from app.core.gate import SafetyState

        idx = joint_id - 1
        base_angles = list(self.current_angles)

        def _eval(deg: int):
            test_angles = list(base_angles)
            test_angles[idx] = float(deg)
            cmd = MoveJointsCommand(joint_angles_deg=test_angles, targets_dict={joint_id: float(deg)}, quiet=True)
            return self.gate.check_move_viability(self.arm_name, cmd, require_connected=False)

        viable, pred_state, pred_dist, _ = _eval(target_val)
        if viable or pred_state != SafetyState.STOP:
            return target_val, False, pred_state, pred_dist

        anchor_int = int(round(anchor_val))
        if anchor_int == target_val:
            return anchor_int, True, pred_state, pred_dist

        anchor_ok, _, _, _ = _eval(anchor_int)
        if not anchor_ok:
            return anchor_int, True, pred_state, pred_dist

        lo_viable = anchor_int
        hi_blocked = target_val
        while abs(hi_blocked - lo_viable) > 1:
            mid = (lo_viable + hi_blocked) // 2
            mid_ok, _, _, _ = _eval(mid)
            if mid_ok:
                lo_viable = mid
            else:
                hi_blocked = mid
        return lo_viable, True, SafetyState.STOP, pred_dist

    def _on_slider_pressed(self, joint_id: int) -> None:
        """Triggered when user presses/starts dragging slider: tracks active interaction."""
        self._active_dragging_joint = joint_id
        if self._danger_popup_interrupted_drag:
            self._danger_popup_interrupted_drag = False
        else:
            self._danger_confirmed_for_drag = False
        self._collision_warned_for_drag = False
        self._pending_collision_notice_dist = None
        self._last_accepted_drag_angle = self.current_angles[joint_id - 1]
        self._normal_drag_origin_angle = self.current_angles[joint_id - 1]

    def _on_slider_value_changed(self, joint_id: int, value: int) -> None:
        """Triggered live on slider drag: updates Current Angle readout immediately (leaves Target box untouched)."""
        idx = joint_id - 1
        prev_angle = self.current_angles[idx]
        if self._last_accepted_drag_angle is None:
            self._last_accepted_drag_angle = prev_angle
        if self._normal_drag_origin_angle is None:
            self._normal_drag_origin_angle = prev_angle
        anchor_val = self._last_accepted_drag_angle

        if self.gate.is_expert_live_drag_enabled and self.gate.is_predictive_guard_enabled:
            clamped_int, was_clamped, _, stop_dist = self._clamp_viable_joint_angle(
                joint_id, value, anchor_val
            )
            if was_clamped:
                self._pending_collision_notice_dist = stop_dist
                if clamped_int != value:
                    self.joint_sliders[idx].blockSignals(True)
                    self.joint_sliders[idx].setValue(clamped_int)
                    self.joint_sliders[idx].blockSignals(False)
                    value = clamped_int
            else:
                self._pending_collision_notice_dist = None

        val_float = float(value)
        if self.joint_sliders[idx].isSliderDown():
            self._active_dragging_joint = joint_id
        else:
            self._active_dragging_joint = None

        # Update Current Angle badge immediately while dragging
        self.joint_val_labels[idx].setText(f"Cur: {val_float:.1f}°")
        self.current_angles[idx] = val_float

        # Update Cartesian XYZ
        fk = self.kinematics.forward_kinematics(self.current_angles, frame="local")
        self.lbl_x.setText(f"X: {fk.x:.1f} mm")
        self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
        self.lbl_z.setText(f"Z: {fk.z:.1f} mm")

        if self.gate.is_expert_live_drag_enabled:
            self._pending_drag_joint = joint_id
            self._pending_drag_val = val_float
            self.joint_angle_commanded.emit(self.arm_name, list(self.current_angles))
            if not self._drag_timer.isActive():
                self._drag_timer.start()

    def _flush_expert_drag(self) -> None:
        """Throttled 25 Hz dispatch for Expert Mode continuous slider dragging."""
        if self._pending_drag_joint is not None and self._pending_drag_val is not None:
            joint_id = self._pending_drag_joint
            target_angle = self._pending_drag_val
            notice_dist = self._pending_collision_notice_dist
            self._pending_drag_joint = None
            self._pending_drag_val = None
            self._pending_collision_notice_dist = None
            self._drag_timer.stop()

            angles = self._get_effective_target_angles()
            angles[joint_id - 1] = target_angle
            speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
            cmd = MoveJointsCommand(
                joint_angles_deg=angles,
                targets_dict={joint_id: target_angle},
                speed_pct=speed_val,
                speed_deg_s=speed_val * 1.5,
                quiet=True,
            )
            if not self._submit_guarded_move(cmd, angles, is_live_drag=True):
                idx = joint_id - 1
                if self._last_accepted_drag_angle is not None:
                    prev_angle = self._last_accepted_drag_angle
                else:
                    link = self.arm_links.get(self.arm_name)
                    actual = list(getattr(link, "current_angles", self.current_angles))
                    prev_angle = actual[idx]
                self.current_angles[idx] = prev_angle
                self.joint_sliders[idx].blockSignals(True)
                self.joint_sliders[idx].setValue(int(round(prev_angle)))
                self.joint_sliders[idx].blockSignals(False)
                self.joint_val_labels[idx].setText(f"Cur: {prev_angle:.1f}°")
                fk = self.kinematics.forward_kinematics(self.current_angles, frame="local")
                self.lbl_x.setText(f"X: {fk.x:.1f} mm")
                self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
                self.lbl_z.setText(f"Z: {fk.z:.1f} mm")
                self.joint_angle_commanded.emit(self.arm_name, list(self.current_angles))
                return
            self.current_angles[joint_id - 1] = target_angle
            self._last_accepted_drag_angle = target_angle

            if (
                notice_dist is not None
                and not self.gate.is_expert_suppress_warnings_enabled
                and not self._collision_warned_for_drag
            ):
                self._collision_warned_for_drag = True
                self._release_active_slider_drag()
                QMessageBox.warning(
                    self,
                    "Collision Predicted",
                    f"Slider limited at maximum boundary before collision "
                    f"(predicted air gap past limit: {notice_dist:.1f} mm).",
                )

    def _submit_guarded_move(
        self,
        cmd: MoveJointsCommand,
        target_angles: List[float],
        is_live_drag: bool = False,
    ) -> bool:
        """Check move viability via CommandGate first; respect granular Expert Mode capability flags."""
        from app.core.gate import SafetyState

        suppress_warn = self.gate.is_expert_suppress_warnings_enabled
        skip_danger = self.gate.is_expert_skip_danger_confirm_enabled
        viable, pred_state, pred_dist, reason = self.gate.check_move_viability(
            self.arm_name, cmd, require_connected=False
        )
        if not viable:
            if not suppress_warn and ("Predictive Guard" in reason or pred_state == SafetyState.STOP):
                if not is_live_drag or not self._collision_warned_for_drag:
                    if is_live_drag:
                        self._collision_warned_for_drag = True
                    self._release_active_slider_drag()
                    title = "Collision Predicted" if pred_state == SafetyState.STOP else "Move Not Viable"
                    QMessageBox.warning(self, title, reason)
            else:
                logger.warning(reason)
            return False

        if not skip_danger and self.gate.is_predictive_guard_enabled and pred_state == SafetyState.DANGER:
            if not is_live_drag or not self._danger_confirmed_for_drag:
                self._release_active_slider_drag()
                reply = QMessageBox.question(
                    self,
                    "Danger Zone Warning",
                    f"This move enters the DANGER zone (predicted air gap: {pred_dist:.1f} mm).\n"
                    "Do you want to proceed anyway?",
                    QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.No,
                )
                if reply != QMessageBox.Yes:
                    return False
                if is_live_drag:
                    self._danger_confirmed_for_drag = True
                    self._danger_popup_interrupted_drag = True
        elif pred_state in (SafetyState.SAFE, SafetyState.CLOSE):
            self._danger_confirmed_for_drag = False
            self._collision_warned_for_drag = False
            self._danger_popup_interrupted_drag = False

        accepted, reason = self.gate.submit_command(self.arm_name, cmd)
        if not accepted:
            if "not connected" in reason.lower() or "disconnected" in reason.lower():
                logger.debug(reason)
                return True
            logger.warning(reason)
            return False
        return True

    def _on_slider_released(self, joint_id: int) -> None:
        """Triggered on slider release (Safe Mode): dispatches motion command."""
        origin_angle = self._normal_drag_origin_angle
        self._active_dragging_joint = None
        self._pending_drag_joint = None
        self._pending_drag_val = None
        self._danger_confirmed_for_drag = False
        self._collision_warned_for_drag = False
        self._danger_popup_interrupted_drag = False
        self._pending_collision_notice_dist = None
        self._last_accepted_drag_angle = None
        self._normal_drag_origin_angle = None
        self._drag_timer.stop()

        if not self.gate.is_expert_live_drag_enabled:
            idx = joint_id - 1
            target_angle = float(self.joint_sliders[idx].value())

            prev_angle = origin_angle if origin_angle is not None else self.current_angles[idx]
            angles = self._get_effective_target_angles()
            angles[idx] = target_angle

            speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
            cmd = MoveJointsCommand(
                joint_angles_deg=angles,
                targets_dict={joint_id: target_angle},
                speed_pct=speed_val,
                speed_deg_s=speed_val * 1.5,
                quiet=False,
            )
            if not self._submit_guarded_move(cmd, angles):
                self.current_angles[idx] = prev_angle
                self.joint_sliders[idx].blockSignals(True)
                self.joint_sliders[idx].setValue(int(round(prev_angle)))
                self.joint_sliders[idx].blockSignals(False)
                self.joint_val_labels[idx].setText(f"Cur: {prev_angle:.1f}°")
                fk = self.kinematics.forward_kinematics(self.current_angles, frame="local")
                self.lbl_x.setText(f"X: {fk.x:.1f} mm")
                self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
                self.lbl_z.setText(f"Z: {fk.z:.1f} mm")
                return

            self.joint_val_labels[idx].setText(f"Cur: {target_angle:.1f}°")
            self.current_angles[idx] = target_angle

            # Update Cartesian XYZ
            fk = self.kinematics.forward_kinematics(angles, frame="local")
            self.lbl_x.setText(f"X: {fk.x:.1f} mm")
            self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
            self.lbl_z.setText(f"Z: {fk.z:.1f} mm")

            self.joint_angle_commanded.emit(self.arm_name, angles)

    def _step_cartesian(self, axis: str, direction: int) -> None:
        """Step end-effector along Cartesian axis via IK."""
        step_mm = self.spin_cart_step.value()
        angles = self._get_current_angles()

        sign = "+" if direction > 0 else "-"
        axis_str = f"{sign}{axis.upper()}"

        success, new_joints, reason = cartesian_jog(
            self.kinematics,
            angles,
            axis=axis_str,
            step_size_mm=step_mm,
            rot_step_deg=step_mm,
            frame="local",
        )

        if success:
            speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
            cart_speed = max(2.0, min(200.0, (speed_val / 100.0) * self.spin_cart_speed.value() * 2.0))
            cmd = MoveJointsCommand(joint_angles_deg=new_joints, speed_deg_s=cart_speed, speed_pct=speed_val)
            if not self._submit_guarded_move(cmd, list(new_joints)):
                return

            self.current_angles = list(new_joints)
            for i in range(min(len(new_joints), 6)):
                self.joint_val_labels[i].setText(f"Cur: {new_joints[i]:.1f}°")
                self.joint_sliders[i].blockSignals(True)
                self.joint_sliders[i].setValue(int(round(new_joints[i])))
                self.joint_sliders[i].blockSignals(False)

            fk = self.kinematics.forward_kinematics(new_joints, frame="local")
            self.lbl_x.setText(f"X: {fk.x:.1f} mm")
            self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
            self.lbl_z.setText(f"Z: {fk.z:.1f} mm")

            self.joint_angle_commanded.emit(self.arm_name, list(new_joints))

    def _on_symmetric_toggled(self, checked: bool) -> None:
        if checked:
            self.gate.enable_collaboration_mode(self.arm_name, "symmetric", self.other_arm)
            # Align follower arm to leader arm's current position at follower's jog speed
            parent_panel = self.parent()
            while parent_panel and not isinstance(parent_panel, JogPanel):
                parent_panel = parent_panel.parent()
            if parent_panel and isinstance(parent_panel, JogPanel):
                leader_widget = parent_panel.arm_a_widget if self.other_arm == "arm_a" else parent_panel.arm_b_widget
                leader_angles = leader_widget._get_current_angles()
                speed_val = self.spin_speed.value() if hasattr(self, "spin_speed") else 25.0
                cmd = MoveJointsCommand(
                    joint_angles_deg=leader_angles,
                    speed_pct=speed_val,
                    speed_deg_s=speed_val * 1.5,
                    quiet=False,
                )
                if not self._submit_guarded_move(cmd, leader_angles):
                    self.gate.disable_collaboration_mode(self.arm_name, "symmetric")
                    self.btn_symmetric.blockSignals(True)
                    self.btn_symmetric.setChecked(False)
                    self.btn_symmetric.blockSignals(False)
                    self.btn_symmetric.setStyleSheet("")
                    return
                self.sync_mirrored_angles(leader_angles)
            self.btn_symmetric.setStyleSheet("background-color: #22543d; color: #68d391; font-weight: 700;")
        else:
            self.gate.disable_collaboration_mode(self.arm_name, "symmetric")
            self.btn_symmetric.setStyleSheet("")

    def sync_mirrored_angles(self, angles: List[float]) -> None:
        """Called when follower arm is in symmetric mode: updates sliders, badges, and XYZ."""
        link = self.arm_links.get(self.arm_name)
        is_live = link is not None and getattr(link, "is_connected", False)

        # Always update target goto inputs so user sees the follower's new commanded target
        for i in range(min(len(angles), 6)):
            self.joint_goto_inputs[i].blockSignals(True)
            self.joint_goto_inputs[i].setValue(angles[i])
            self.joint_goto_inputs[i].blockSignals(False)

        # If offline / not connected, update current angles and sliders directly
        if not is_live:
            self.current_angles = list(angles)
            for i in range(min(len(angles), 6)):
                new_text = f"Cur: {angles[i]:.1f}°"
                if self.joint_val_labels[i].text() != new_text:
                    self.joint_val_labels[i].setText(new_text)
                target_slider_val = int(round(angles[i]))
                if self.joint_sliders[i].value() != target_slider_val:
                    self.joint_sliders[i].blockSignals(True)
                    self.joint_sliders[i].setValue(target_slider_val)
                    self.joint_sliders[i].blockSignals(False)

            fk = self.kinematics.forward_kinematics(angles, frame="local")
            self.lbl_x.setText(f"X: {fk.x:.1f} mm")
            self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
            self.lbl_z.setText(f"Z: {fk.z:.1f} mm")

    def update_telemetry(self, angles: List[float]) -> None:
        """Update live angles, slider positions, and Cartesian readouts from hardware telemetry."""
        angles_changed = False
        for i in range(min(len(angles), 6)):
            is_active = (
                self.joint_sliders[i].isSliderDown()
                or (getattr(self, "_active_dragging_joint", None) == (i + 1))
                or (self._pending_drag_joint == (i + 1))
            )
            if not is_active:
                if abs(self.current_angles[i] - angles[i]) > 0.02:
                    angles_changed = True
                    self.current_angles[i] = angles[i]
                    new_text = f"Cur: {angles[i]:.1f}°"
                    if self.joint_val_labels[i].text() != new_text:
                        self.joint_val_labels[i].setText(new_text)

                    target_slider_val = int(round(angles[i]))
                    if self.joint_sliders[i].value() != target_slider_val:
                        self.joint_sliders[i].blockSignals(True)
                        self.joint_sliders[i].setValue(target_slider_val)
                        self.joint_sliders[i].blockSignals(False)

        # Update Cartesian XYZ only if angles actually changed
        if angles_changed:
            fk = self.kinematics.forward_kinematics(self.current_angles, frame="local")
            self.lbl_x.setText(f"X: {fk.x:.1f} mm")
            self.lbl_y.setText(f"Y: {fk.y:.1f} mm")
            self.lbl_z.setText(f"Z: {fk.z:.1f} mm")


class JogPanel(QWidget):
    """Container holding Arm A and Arm B jog panels side by side with symmetric cross-synchronization."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links

        layout = QHBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(8)

        from PySide6.QtWidgets import QScrollArea
        from app.ui.theme import apply_dark_palette, configure_scroll_area

        apply_dark_palette(self)
        self.setAutoFillBackground(True)

        scroll_a = QScrollArea()
        scroll_a.setWidgetResizable(True)
        configure_scroll_area(scroll_a)
        self.arm_a_widget = ArmJogWidget("arm_a", gate=gate, arm_links=arm_links, parent=self)
        scroll_a.setWidget(self.arm_a_widget)

        scroll_b = QScrollArea()
        scroll_b.setWidgetResizable(True)
        configure_scroll_area(scroll_b)
        self.arm_b_widget = ArmJogWidget("arm_b", gate=gate, arm_links=arm_links, parent=self)
        scroll_b.setWidget(self.arm_b_widget)

        layout.addWidget(scroll_a)
        layout.addWidget(scroll_b)

        # Cross-arm symmetric synchronization
        self.arm_a_widget.joint_angle_commanded.connect(self._on_arm_angle_commanded)
        self.arm_b_widget.joint_angle_commanded.connect(self._on_arm_angle_commanded)

    def _on_arm_angle_commanded(self, source_arm: str, angles: List[float]) -> None:
        """When an arm moves, update the other arm's UI sliders and current badges if it has Symmetric mode enabled."""
        if len(angles) < 6:
            return
        if source_arm == "arm_a" and self.arm_b_widget.btn_symmetric.isChecked():
            # Follower takes the exact same joint angles
            self.arm_b_widget.sync_mirrored_angles(list(angles))
        elif source_arm == "arm_b" and self.arm_a_widget.btn_symmetric.isChecked():
            self.arm_a_widget.sync_mirrored_angles(list(angles))

    def update_arm_telemetry(self, arm_name: str, angles: List[float]) -> None:
        if arm_name == "arm_a":
            self.arm_a_widget.update_telemetry(angles)
        elif arm_name == "arm_b":
            self.arm_b_widget.update_telemetry(angles)
