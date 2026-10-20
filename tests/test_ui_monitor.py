"""Headless tests for MonitorMode."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.gate import CommandGate
from app.core.arm_link import FakeArmLink
from app.ui.modes.monitor_mode import MonitorMode


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def monitor_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    mode = MonitorMode(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    return mode, gate, arm_a, arm_b


def test_monitor_mode_tabs_and_structure(monitor_setup):
    mode, gate, arm_a, arm_b = monitor_setup

    # Verify 2 sub-tabs: Monitoring numbers & Monitoring graphs
    assert mode.sub_tabs.count() == 2
    assert mode.sub_tabs.tabText(0) == "Monitoring numbers"
    assert mode.sub_tabs.tabText(1) == "Monitoring graphs"

    # Verify 12 motor readout cards (6 for Arm A, 6 for Arm B)
    assert len(mode.motor_cards_a) == 6
    assert len(mode.motor_cards_b) == 6

    # Verify graph options: Info type & Timeline
    assert mode.combo_info_type.count() >= 2
    assert mode.combo_timeline.count() >= 8
    assert "Last program cycle" in [mode.combo_timeline.itemText(i) for i in range(mode.combo_timeline.count())]

    # Verify 6 motor plots + 1 total power plot per arm
    assert len(mode.plots_a) == 6
    assert len(mode.plots_b) == 6
    assert mode.total_power_plot_a is not None
    assert mode.total_power_plot_b is not None
