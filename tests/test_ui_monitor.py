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


def test_monitor_fixed_axes_and_yaml_limits(monitor_setup):
    mode, gate, arm_a, arm_b = monitor_setup

    # Verify mouse drag & auto-range are disabled on all plots to prevent auto-zooming
    for pw in mode.plots_a + mode.plots_b + [mode.total_power_plot_a, mode.total_power_plot_b]:
        # Auto-range must be disabled
        vb = pw.getViewBox()
        assert vb.state["autoRange"][0] is False or vb.state["autoRange"][1] is False
        assert vb.state["mouseEnabled"] == [False, False]

    # Verify initial timeline is "Last minute" with X-range from -60 to 0
    mode.combo_timeline.setCurrentText("Last minute")
    mode.combo_info_type.setCurrentText("Ampere")

    vb_a0 = mode.plots_a[0].getViewBox()
    view_x, view_y = vb_a0.viewRange()
    assert abs(view_x[0] - (-60.0)) < 1.0
    assert abs(view_x[1] - 0.0) < 1.0
    # Ampere Y range from YAML (0 to 3.0 A)
    assert abs(view_y[0] - 0.0) < 0.1
    assert abs(view_y[1] - 3.0) < 0.1

    # Switch to Temperature
    mode.combo_info_type.setCurrentText("Temperature")
    view_x, view_y = mode.plots_a[0].getViewBox().viewRange()
    assert abs(view_y[0] - 15.0) < 0.1
    assert abs(view_y[1] - 85.0) < 0.1

    # Switch to Power
    mode.combo_info_type.setCurrentText("Power")
    view_x, view_y = mode.plots_a[0].getViewBox().viewRange()
    # Motor power: 3A * 12V = 36W
    assert abs(view_y[0] - 0.0) < 0.1
    assert abs(view_y[1] - 36.0) < 0.1

    # Total power plot Y-limit: 120W
    tp_x, tp_y = mode.total_power_plot_a.getViewBox().viewRange()
    assert abs(tp_y[0] - 0.0) < 0.1
    assert abs(tp_y[1] - 120.0) < 0.1


def test_monitor_historical_queries_and_retrieval(monitor_setup):
    mode, gate, arm_a, arm_b = monitor_setup

    # Select "Last week" timeline
    mode.combo_timeline.setCurrentText("Last week")
    vb_a0 = mode.plots_a[0].getViewBox()
    view_x, _ = vb_a0.viewRange()
    # 7 days = 604800 seconds
    assert abs(view_x[0] - (-604800.0)) < 1.0
    assert abs(view_x[1] - 0.0) < 1.0

    # Ensure curves have data from the database
    curve_data_x, curve_data_y = mode.curves_a[0].getData()
    assert curve_data_x is not None
    assert len(curve_data_x) > 0


def test_temperature_dynamics_in_fake_link():
    link = FakeArmLink("arm_a")
    link.connect()
    try:
        initial_t = list(link.temperatures_c)
        # J1 idle baseline is 36.5
        assert 35.0 <= initial_t[0] <= 38.0
        # Check raw temp state exists
        assert hasattr(link, "_raw_temps")
    finally:
        link.disconnect()

