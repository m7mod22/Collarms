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
    # Normal DRV8825 motor power: 3A * 24V = 72W; J2 TB6600: 4.5A * 24V = 108W
    assert abs(view_y[0] - 0.0) < 0.1
    assert abs(view_y[1] - 72.0) < 0.1

    _, j2_pwr_y = mode.plots_a[1].getViewBox().viewRange()
    assert abs(j2_pwr_y[0] - 0.0) < 0.1
    assert abs(j2_pwr_y[1] - 108.0) < 0.1

    mode.combo_info_type.setCurrentText("Ampere")
    _, j2_curr_y = mode.plots_a[1].getViewBox().viewRange()
    assert abs(j2_curr_y[0] - 0.0) < 0.1
    assert abs(j2_curr_y[1] - 4.5) < 0.1

    # Switch to Lost Steps (0 to 50 steps)
    mode.combo_info_type.setCurrentText("Lost Steps")
    _, ls_y = mode.plots_a[0].getViewBox().viewRange()
    assert abs(ls_y[0] - 0.0) < 0.1
    assert abs(ls_y[1] - 50.0) < 0.1

    # Total power plot Y-limit: 240W (always Total Power (W) even in Ampere mode)
    tp_x, tp_y = mode.total_power_plot_a.getViewBox().viewRange()
    assert abs(tp_y[0] - 0.0) < 0.1
    assert abs(tp_y[1] - 240.0) < 0.1

    # Switch to Ampere and verify Total Power plot remains 240W and Total Power label
    mode.combo_info_type.setCurrentText("Ampere")
    tp_x, tp_y = mode.total_power_plot_a.getViewBox().viewRange()
    assert abs(tp_y[1] - 240.0) < 0.1


def test_monitor_historical_queries_and_retrieval(monitor_setup):
    mode, gate, arm_a, arm_b = monitor_setup

    # Select "Last week" timeline (scaled to -7.0 days)
    mode.combo_timeline.setCurrentText("Last week")
    vb_a0 = mode.plots_a[0].getViewBox()
    view_x, _ = vb_a0.viewRange()
    # 7 days on relative days scale = -7.0 to 0.0 days
    assert abs(view_x[0] - (-7.0)) < 0.2
    assert abs(view_x[1] - 0.0) < 0.1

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


def test_monitor_scroll_and_resize_stability(monitor_setup):
    """Verify that rapid scrolling and resizing of 14 PlotWidgets executes smoothly with no crash."""
    mode, gate, arm_a, arm_b = monitor_setup

    # Switch to graphs sub-tab
    mode.sub_tabs.setCurrentIndex(1)
    assert mode.sub_tabs.currentIndex() == 1

    # Simulate incoming telemetry
    from app.core.protocol import EnvironmentResponse
    env_resp = EnvironmentResponse(
        currents_ma=[250.0] * 6,
        temperatures_c=[32.0] * 6,
    )
    mode.on_telemetry("arm_a", env_resp)

    # Trigger refresh
    mode._refresh_live_data()

    # Find the QScrollArea in graphs tab
    graphs_tab = mode.sub_tabs.widget(1)
    from PySide6.QtWidgets import QScrollArea
    scroll_area = graphs_tab.findChild(QScrollArea)
    assert scroll_area is not None

    # Simulate rapid vertical scrolling (page slide)
    v_bar = scroll_area.verticalScrollBar()
    for scroll_pos in [0, 200, 500, 800, 1200, 500, 0]:
        v_bar.setValue(scroll_pos)
        mode._refresh_live_data()

    # Simulate splitter resizing (slide panel resize events)
    from PySide6.QtCore import QSize
    for w, h in [(800, 600), (1200, 800), (600, 400), (1024, 768)]:
        mode.resize(QSize(w, h))
        mode._refresh_live_data()

    # Ensure curve data is valid and no exceptions thrown
    c_x, c_y = mode.curves_a[0].getData()
    assert c_x is not None
    assert len(c_x) > 0


def test_monitor_recording_and_clear_buttons(monitor_setup, monkeypatch):
    """Verify that Pause/Resume recording toggles correctly and Clear History empties DB & curves."""
    mode, gate, arm_a, arm_b = monitor_setup

    # Verify buttons exist in graphs tab
    assert hasattr(mode, "btn_toggle_recording")
    assert hasattr(mode, "btn_clear_history")
    assert mode.btn_toggle_recording.text() == "⏸ Pause Recording"
    assert mode.manager.recording_enabled is True

    # 1. Click Pause Recording
    mode.btn_toggle_recording.click()
    assert mode.manager.recording_enabled is False
    assert mode.btn_toggle_recording.text() == "▶ Resume Recording"

    # 2. Click Resume Recording
    mode.btn_toggle_recording.click()
    assert mode.manager.recording_enabled is True
    assert mode.btn_toggle_recording.text() == "⏸ Pause Recording"

    # 3. Test Clear History with confirmation
    from PySide6.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, "question", lambda *args, **kwargs: QMessageBox.Yes)

    # Ingest dummy data first
    mode.manager.record_telemetry("arm_a", 1, 0.0, 0.0, 450.0)
    assert len(mode.manager._uncommitted_samples) >= 1

    # Click clear history
    mode.btn_clear_history.click()
    assert len(mode.manager._uncommitted_samples) == 0
    # Check 60-second in-memory deque was reset to 0.0
    latest_pt = mode._history["arm_a"][1]["current"][-1]
    assert latest_pt[1] == 0.0


def test_monitor_all_motor_cards_health_perfect(monitor_setup):
    """Verify all 12 motor cards in numbers tab display PERFECT and moving arm preserves PERFECT."""
    mode, gate, arm_a, arm_b = monitor_setup
    from app.core.protocol import PositionResponse

    # All initial 12 cards must display PERFECT
    for card in mode.motor_cards_a + mode.motor_cards_b:
        assert card.lbl_health.text() == "PERFECT"

    # Simulate manual movement of 45 degrees on arm A
    pos_resp = PositionResponse(
        stepper_angles_deg=[45.0, 30.0, -15.0, 0.0, 10.0, -5.0],
        encoder_angles_deg=[45.0, 30.0, -15.0, 0.0, 10.0, -5.0],
    )
    mode.on_telemetry("arm_a", pos_resp)

    # Health must remain PERFECT on all cards
    for card in mode.motor_cards_a:
        assert card.lbl_health.text() == "PERFECT"


def test_main_window_health_badges_remain_perfect(monitor_setup):
    """Verify MainWindow Arm A & Arm B health badges start Perfect and remain Perfect during motion."""
    mode, gate, arm_a, arm_b = monitor_setup
    from app.ui.main_window import MainWindow
    from app.core.protocol import PositionResponse

    win = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    try:
        assert win.arm_a_health_badge.text() == "Perfect"
        assert win.arm_b_health_badge.text() == "Perfect"

        # Simulate motion on Arm A
        pos_resp = PositionResponse(
            stepper_angles_deg=[45.0, 30.0, -15.0, 0.0, 10.0, -5.0],
            encoder_angles_deg=[45.0, 30.0, -15.0, 0.0, 10.0, -5.0],
        )
        win._on_telemetry_received("arm_a", pos_resp)

        # Health badge must stay Perfect during normal motion (synced from compiled report)
        assert win.arm_a_health_badge.text() == "Perfect"
        assert win.arm_b_health_badge.text() == "Perfect"

        # Simulation EnvironmentResponse via FakeArmLink must NOT contaminate real-operation diagnosis
        from app.core.protocol import EnvironmentResponse
        sim_env = EnvironmentResponse(
            temperatures_c=[91.0, 91.0, 91.0, 91.0, 91.0, 91.0],
            currents_ma=[2800.0, 4400.0, 2800.0, 2800.0, 2000.0, 2000.0],
        )
        win._on_telemetry_received("arm_a", sim_env)
        sim_compile = win.analytics_mode.compile_now()
        assert sim_compile.joints[("arm_a", 1)].sample_count == 0
        assert win.arm_a_health_badge.text() == "Perfect"

        # When compiled report degrades Arm A Joint 1 from REAL operation, top toolbar & Monitor cards sync identically
        import time as _t
        from app.core.telemetry import MotorHealthStatus, MotorTelemetrySample
        now = _t.time()
        day_start = now - 86400.0
        win.monitor_mode.manager.db.insert_raw_batch([
            # Baseline healthy (first hour)
            *(
                MotorTelemetrySample(
                    arm="arm_a", joint_id=1, target_deg=0.0, actual_deg=0.0,
                    current_ma=700.0, temperature_c=32.0, lost_steps=0,
                    timestamp=day_start + 300.0 + i * 60.0, is_real=True,
                )
                for i in range(3)
            ),
            # Recent fault (last hour)
            *(
                MotorTelemetrySample(
                    arm="arm_a", joint_id=1, target_deg=0.0, actual_deg=0.0,
                    current_ma=2550.0, temperature_c=84.0, lost_steps=15,
                    timestamp=now - 1200.0 + i * 60.0, is_real=True,
                )
                for i in range(3)
            ),
        ])
        report = win.analytics_mode.compile_now()
        assert report.joints[("arm_a", 1)].health_state == MotorHealthStatus.FAULTY
        assert win.arm_a_health_badge.text() == "Faulty"
        assert win.monitor_mode.motor_cards_a[0].lbl_health.text() == "FAULTY"
        assert win.arm_b_health_badge.text() == "Perfect"
    finally:
        win.close()



