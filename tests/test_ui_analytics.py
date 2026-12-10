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
