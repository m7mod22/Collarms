"""Headless tests for Collarms UI Shell and Top Header Bar."""

import os
import pytest

# Ensure headless Qt environment
os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.gate import CommandGate, SafetyState
from app.core.arm_link import FakeArmLink
from app.ui.main_window import MainWindow


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def test_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    window = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    return window, gate, arm_a, arm_b


def test_top_header_and_mode_tabs(test_setup):
    window, gate, arm_a, arm_b = test_setup
    assert window.windowTitle() == "Collarms"

    # Verify 6 mode tabs
    tab_names = [window.mode_tabs.tabText(i) for i in range(window.mode_tabs.count())]
    expected_tabs = [
        "Monitor",
        "Manual jog",
        "Teach",
        "Run program",
        "Analytics and diagnosis",
        "Options",
    ]
    assert tab_names == expected_tabs

    # Verify top header widgets
    assert hasattr(window, "estop_btn")
    assert hasattr(window, "home_btn")
    assert hasattr(window, "arm_a_state_badge")
    assert hasattr(window, "arm_b_state_badge")
    assert hasattr(window, "maintenance_badge")
    assert hasattr(window, "collision_badge")

    # Verify default states
    assert "IDLE" in window.arm_a_state_badge.text()
    assert "IDLE" in window.arm_b_state_badge.text()
    assert "Far" in window.collision_badge.text()


def test_teach_mode_auto_hides_terminals(test_setup):
    window, gate, arm_a, arm_b = test_setup
    assert not window.terminal_panel.isHidden()

    # Switch to Teach mode (tab index 2)
    window.mode_tabs.setCurrentIndex(2)
    assert window.terminal_panel.isHidden()

    # Switch back to Monitor mode (tab index 0)
    window.mode_tabs.setCurrentIndex(0)
    assert not window.terminal_panel.isHidden()


def test_live_toolbar_clock_and_shared_telemetry_manager(test_setup):
    window, gate, arm_a, arm_b = test_setup
    assert hasattr(window, "lbl_live_clock")
    clock_txt = window.lbl_live_clock.text()
    assert len(clock_txt) == 19 and "-" in clock_txt and ":" in clock_txt
    assert window.analytics_mode.telemetry_manager is window.monitor_mode.manager
    assert window.analytics_mode.minimumSizeHint().width() <= window.monitor_mode.minimumSizeHint().width()
    assert window.mode_tabs.minimumSizeHint().width() <= 685
