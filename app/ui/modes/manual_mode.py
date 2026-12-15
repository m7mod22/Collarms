"""Mode 2: Manual Jog Mode.

Implements Section 2 of UI Specification:
- Sub-tab 1: Direct manual jog (embedded JogPanel).
- Sub-tab 2: Delta Teleop (Dual Delta-Pen Teleoperation Panel).
"""

from __future__ import annotations

from typing import Dict, Optional

from PySide6.QtWidgets import QScrollArea, QTabWidget, QVBoxLayout, QWidget

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.protocol import DeltaControllerResponse
from app.ui.theme import configure_scroll_area
from app.ui.widgets.delta_teleop_panel import DeltaTeleopPanel
from app.ui.widgets.jog_panel import JogPanel


class ManualJogMode(QWidget):
    """Manual Jog Mode page hosting direct manual jog and Delta Teleop control."""

    def __init__(
        self,
        gate: CommandGate,
        arm_links: Dict[str, BaseArmLink],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.gate = gate
        self.arm_links = arm_links

        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        self.sub_tabs = QTabWidget(self)

        # Tab 1: Direct manual jog (wrapped in QScrollArea for smooth scrolling)
        scroll_jog = QScrollArea()
        scroll_jog.setWidgetResizable(True)
        configure_scroll_area(scroll_jog)
        self.jog_panel = JogPanel(gate=gate, arm_links=arm_links, parent=self)
        scroll_jog.setWidget(self.jog_panel)
        self.sub_tabs.addTab(scroll_jog, "Direct manual jog")

        # Tab 2: Delta Teleop (Dual Delta-Pen Teleoperation)
        scroll_teleop = QScrollArea()
        scroll_teleop.setWidgetResizable(True)
        configure_scroll_area(scroll_teleop)
        self.delta_teleop_panel = DeltaTeleopPanel(gate=gate, arm_links=arm_links, parent=self)
        scroll_teleop.setWidget(self.delta_teleop_panel)
        self.sub_tabs.addTab(scroll_teleop, "Delta Teleop")

        layout.addWidget(self.sub_tabs)

    def on_telemetry(self, arm_name: str, angles: list[float]) -> None:
        if hasattr(self, "jog_panel"):
            self.jog_panel.update_arm_telemetry(arm_name, angles)

    def on_controller_telemetry(self, arm_name: str, response: DeltaControllerResponse) -> None:
        if hasattr(self, "delta_teleop_panel"):
            self.delta_teleop_panel.on_controller_telemetry(arm_name, response)
