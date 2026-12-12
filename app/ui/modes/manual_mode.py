"""Mode 2: Manual Jog Mode.

Implements Section 2 of UI Specification:
- Sub-tab 1: Direct manual jog (embedded JogPanel).
- Sub-tab 2: Two-arm mimic manual jog (placeholder under review).
"""

from __future__ import annotations

from typing import Dict, Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QLabel, QTabWidget, QVBoxLayout, QWidget

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.ui.widgets.jog_panel import JogPanel


class ManualJogMode(QWidget):
    """Manual Jog Mode page hosting direct manual jog and mimic jog placeholder."""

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

        from PySide6.QtWidgets import QScrollArea
        from app.ui.theme import configure_scroll_area

        # Tab 1: Direct manual jog (wrapped in QScrollArea for smooth scrolling)
        scroll_jog = QScrollArea()
        scroll_jog.setWidgetResizable(True)
        configure_scroll_area(scroll_jog)
        self.jog_panel = JogPanel(gate=gate, arm_links=arm_links, parent=self)
        scroll_jog.setWidget(self.jog_panel)
        self.sub_tabs.addTab(scroll_jog, "Direct manual jog")

        # Tab 2: Two-arm mimic manual jog (On hold per spec 2.2)
        mimic_widget = QWidget()
        mimic_layout = QVBoxLayout(mimic_widget)
        mimic_layout.setAlignment(Qt.AlignCenter)

        title = QLabel("Two-Arm Mimic Manual Jog")
        title.setStyleSheet("font-size: 18px; font-weight: 700; color: #a0aec0;")
        desc = QLabel(
            "This mode allows small physical twin controller arms to guide the main robots.\n"
            "Status: On hold pending hardware setup and review with the engineering team."
        )
        desc.setStyleSheet("color: #718096; font-size: 13px; text-align: center;")
        desc.setAlignment(Qt.AlignCenter)

        mimic_layout.addWidget(title)
        mimic_layout.addWidget(desc)
        self.sub_tabs.addTab(mimic_widget, "Two-arm mimic manual jog")

        layout.addWidget(self.sub_tabs)

    def on_telemetry(self, arm_name: str, angles: list[float]) -> None:
        if hasattr(self, "jog_panel"):
            self.jog_panel.update_arm_telemetry(arm_name, angles)
