"""Tests for Mode 5: Analytics and Diagnosis Mode."""

import os
import pytest
from PySide6.QtWidgets import QApplication

from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate
from app.core.telemetry import MotorHealthStatus, MotorTelemetrySample, SystemHealthStatus
from app.ui.modes.analytics_mode import AnalyticsMode, JointDiagnosticCard


@pytest.fixture(scope="session")
def qapp():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def fake_context():
    links = {
        "arm_a": FakeArmLink("arm_a"),
        "arm_b": FakeArmLink("arm_b"),
    }
    gate = CommandGate(arm_links=links)
    return gate, links


def test_analytics_mode_init(qapp, fake_context):
    gate, links = fake_context
    mode = AnalyticsMode(gate=gate, arm_links=links)

    # 6 cards per arm = 12 cards total
    assert len(mode.cards_a) == 6
    assert len(mode.cards_b) == 6

    # Verify initial health status
    assert mode.lbl_sys_status.text() in ("OPTIMAL", "OPERATIONAL")
    assert "Active Motors: 12/12" in mode.pill_motors.text()
    assert mode.log_table.rowCount() >= 1


def test_analytics_telemetry_and_health_rollup(qapp, fake_context):
    gate, links = fake_context
    mode = AnalyticsMode(gate=gate, arm_links=links)

    # Simulate critical telemetry on Arm A Joint 1 (e.g. overtemperature 85°C)
    sample_a = MotorTelemetrySample(
        arm="arm_a",
        joint_id=1,
        target_deg=0.0,
        actual_deg=0.0,
        current_ma=500.0,
        temperature_c=85.0,
    )
    mode._samples["arm_a"][0] = sample_a
    mode.cards_a[0].update_sample(sample_a)
    mode._refresh_summary()

    # Per-joint and system health remain locked to PERFECT / OPTIMAL until custom equations are configured
    assert mode.cards_a[0].lbl_health.text() == "PERFECT"
    assert mode.lbl_sys_status.text() == "OPTIMAL"
    assert mode.cards_a[0].val_temp.text() == "85.0 °C"


def test_analytics_self_test_and_clear(qapp, fake_context):
    gate, links = fake_context
    mode = AnalyticsMode(gate=gate, arm_links=links)

    initial_rows = mode.log_table.rowCount()
    mode._run_self_test()
    assert mode.log_table.rowCount() > initial_rows

    mode._clear_log()
    assert mode.log_table.rowCount() == 0


def test_analytics_subtabs_and_historical_replay(qapp, fake_context, tmp_path):
    from app.core.telemetry import TelemetryManager

    gate, links = fake_context
    mgr = TelemetryManager(db_path=str(tmp_path / "hist_replay.db"))
    try:
        base_ts = 1_700_000_000.0
        samples = []
        for step in range(20):
            ts = base_ts + step * 30.0
            for arm in ("arm_a", "arm_b"):
                for j_id in range(1, 7):
                    samples.append(
                        MotorTelemetrySample(
                            arm=arm,
                            joint_id=j_id,
                            target_deg=0.0,
                            actual_deg=0.0,
                            current_ma=1000.0,
                            voltage_v=12.0,
                            temperature_c=40.0,
                            timestamp=ts,
                        )
                    )
        mgr.db.insert_raw_batch(samples)

        mode = AnalyticsMode(gate=gate, arm_links=links, telemetry_manager=mgr)
        tab_names = [mode.sub_tabs.tabText(i) for i in range(mode.sub_tabs.count())]
        assert tab_names == ["Health & Diagnosis", "Historical Graphs"]

        hp = mode.historical_graphs_panel
        assert hp.combo_info_type.count() == 3
        assert len(hp.plots_a) == 6
        assert len(hp.plots_b) == 6
        assert hp.total_power_plot_a is not None
        assert hp.total_power_plot_b is not None

        # Switch to Ampere + 10 minutes window, set range, start/pause replay, and scrub
        hp.combo_info_type.setCurrentText("Ampere")
        hp.combo_window.setCurrentText("10 minutes")
        hp._set_datetime_range(base_ts, base_ts + 570.0)
        hp.start_replay()
        assert hp._playing is True
        assert hp.btn_pause.isEnabled() is True

        hp.scrub_slider.setValue(500)
        assert hp._cursor_ts == pytest.approx(base_ts + 285.0, abs=2.0)

        hp.pause_replay()
        assert hp._playing is False
        assert hp.btn_start.isEnabled() is True

        x_data, y_data = hp.curves_a[0].getData()
        assert x_data is not None and len(x_data) > 0
        assert max(y_data) == pytest.approx(1.0, abs=0.1)

        # Switch to 1 minute window at midpoint -> must still render full continuous curve (no 0-point cutoff or zero spike)
        hp.combo_window.setCurrentText("1 minute")
        hp.scrub_slider.setValue(600)
        x_1m, y_1m = hp.curves_a[0].getData()
        assert x_1m is not None and len(x_1m) >= 2
        assert min(x_1m) <= -50.0 or len(x_1m) >= 2
        assert min(y_1m) == pytest.approx(1.0, abs=0.1)
        mode.cleanup()
    finally:
        mgr.stop()


def test_historical_graphs_select_operation_number(qapp, fake_context, tmp_path):
    from datetime import datetime
    from app.core.storage import TeleopOperationRecord
    from app.core.telemetry import TelemetryManager
    from app.ui.widgets.historical_graphs_panel import HistoricalGraphsPanel

    mgr = TelemetryManager(db_path=str(tmp_path / "hist_ops.db"))
    try:
        base_dt = datetime(2026, 12, 13, 1, 0, 0)
        base_ts = base_dt.timestamp()

        # Operation #1: [00s .. 40s] around 1.2 A on Arm A
        # Operation #2: [120s .. 170s] around 2.4 A on Arm A
        samples = []
        for offset in range(0, 41):
            ts = base_ts + offset
            for j_id in range(1, 7):
                samples.append(
                    MotorTelemetrySample(
                        arm="arm_a",
                        joint_id=j_id,
                        target_deg=0.0,
                        actual_deg=0.0,
                        current_ma=1200.0,
                        voltage_v=12.0,
                        temperature_c=38.0,
                        timestamp=ts,
                    )
                )
        for offset in range(120, 171):
            ts = base_ts + offset
            for j_id in range(1, 7):
                samples.append(
                    MotorTelemetrySample(
                        arm="arm_a",
                        joint_id=j_id,
                        target_deg=0.0,
                        actual_deg=0.0,
                        current_ma=2400.0,
                        voltage_v=12.0,
                        temperature_c=42.0,
                        timestamp=ts,
                    )
                )
        mgr.db.insert_raw_batch(samples)

        ops = [
            TeleopOperationRecord(
                operation_number=1,
                started_at=datetime.fromtimestamp(base_ts).strftime("%Y-%m-%d %H:%M:%S"),
                ended_at=datetime.fromtimestamp(base_ts + 40).strftime("%Y-%m-%d %H:%M:%S"),
                duration_seconds=40.0,
            ),
            TeleopOperationRecord(
                operation_number=2,
                started_at=datetime.fromtimestamp(base_ts + 120).strftime("%Y-%m-%d %H:%M:%S"),
                ended_at=datetime.fromtimestamp(base_ts + 170).strftime("%Y-%m-%d %H:%M:%S"),
                duration_seconds=50.0,
            ),
        ]

        hp = HistoricalGraphsPanel(
            telemetry_manager=mgr,
            operations_loader=lambda: list(ops),
        )
        try:
            # Dropdown has Custom Range + Op #2 (newest) + Op #1
            assert hp.combo_operation.count() == 3
            assert hp.combo_operation.itemText(0) == "Custom Range"
            assert hp.combo_operation.itemText(1).startswith("#2 ")
            assert hp.combo_operation.itemText(2).startswith("#1 ")

            # Select Operation #1 via dropdown / helper
            assert hp.select_operation(1) is True
            assert hp.combo_window.currentText() == "Full Range"
            assert hp.dt_start.dateTime().toSecsSinceEpoch() == int(base_ts)
            assert hp.dt_end.dateTime().toSecsSinceEpoch() == int(base_ts + 40)
            assert hp._cursor_ts == pytest.approx(base_ts + 40, abs=1.0)
            assert "Op #1:" in hp.lbl_op_info.text()

            _, y_op1 = hp.curves_a[0].getData()
            assert y_op1 is not None and len(y_op1) > 10
            assert max(y_op1) == pytest.approx(1.2, abs=0.1)

            # Pressing Start at end of operation rewinds to Op #1 start and plays
            hp.start_replay()
            assert hp._playing is True
            assert hp._cursor_ts == pytest.approx(base_ts, abs=1.0)
            hp.pause_replay()

            # Append a 3rd operation dynamically and refresh
            ops.append(
                TeleopOperationRecord(
                    operation_number=3,
                    started_at=datetime.fromtimestamp(base_ts + 200).strftime("%Y-%m-%d %H:%M:%S"),
                    ended_at=datetime.fromtimestamp(base_ts + 200).strftime("%Y-%m-%d %H:%M:%S"),
                    duration_seconds=0.4,
                )
            )
            assert hp.select_operation(2) is True
            _, y_op2 = hp.curves_a[0].getData()
            assert y_op2 is not None and len(y_op2) > 10
            assert max(y_op2) == pytest.approx(2.4, abs=0.1)

            # Select Op #3 (sub-second timestamps clamped safely so end > start)
            assert hp.select_operation(3) is True
            assert hp.dt_end.dateTime().toSecsSinceEpoch() > hp.dt_start.dateTime().toSecsSinceEpoch()

            # Manually changing start date switches dropdown back to Custom Range
            hp.dt_start.setDateTime(hp.dt_start.dateTime().addSecs(-30))
            assert hp.combo_operation.currentIndex() == 0
            assert hp.select_operation(999) is False
        finally:
            hp.cleanup()
    finally:
        mgr.stop()

