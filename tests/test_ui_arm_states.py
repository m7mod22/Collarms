"""Unit tests for MainWindow Arm State Badges (IDLE, MANUAL, RUNNING, FAULT)."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate
from app.core.protocol import ArmState, StatusResponse, FaultCode
from app.ui.main_window import MainWindow


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def window_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    win = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    yield win, gate, arm_a, arm_b
    win.close()


def test_initial_arm_state_badges(window_setup):
    win, gate, arm_a, arm_b = window_setup
    assert win.arm_a_state_badge.text() == "Arm A: IDLE"
    assert win.arm_b_state_badge.text() == "Arm B: IDLE"


def test_update_arm_state_badge_direct_calls(window_setup):
    win, gate, arm_a, arm_b = window_setup

    # Test MANUAL state (manual jogging/control)
    win._update_arm_state_badge("arm_a", "MANUAL")
    assert win.arm_a_state_badge.text() == "Arm A: MANUAL"
    assert "#2b6cb0" in win.arm_a_state_badge.styleSheet()

    # Test RUNNING state (automated program running)
    win._update_arm_state_badge("arm_a", "RUNNING")
    assert win.arm_a_state_badge.text() == "Arm A: RUNNING"
    assert "#22543d" in win.arm_a_state_badge.styleSheet()

    # Test FAULT state
    win._update_arm_state_badge("arm_a", "FAULT")
    assert win.arm_a_state_badge.text() == "Arm A: FAULT"
    assert "#742a2a" in win.arm_a_state_badge.styleSheet()

    # Test HOMING state
    win._update_arm_state_badge("arm_a", "HOMING")
    assert win.arm_a_state_badge.text() == "Arm A: HOMING"

    # Test IDLE state
    win._update_arm_state_badge("arm_a", "IDLE")
    assert win.arm_a_state_badge.text() == "Arm A: IDLE"
    assert "#4a5568" in win.arm_a_state_badge.styleSheet()


def test_telemetry_status_response_updates_arm_state(window_setup):
    win, gate, arm_a, arm_b = window_setup

    # Jogging status response -> Arm A: MANUAL
    resp_jog = StatusResponse(state=ArmState.JOGGING, fault_code=FaultCode.NONE, message="Jogging")
    win._on_telemetry_received("arm_a", resp_jog)
    assert win.arm_a_state_badge.text() == "Arm A: MANUAL"

    # Moving status response (without program running) -> Arm A: MANUAL
    resp_move = StatusResponse(state=ArmState.MOVING, fault_code=FaultCode.NONE, message="Moving")
    win._on_telemetry_received("arm_a", resp_move)
    assert win.arm_a_state_badge.text() == "Arm A: MANUAL"

    # Idle status response -> Arm A: IDLE
    resp_idle = StatusResponse(state=ArmState.IDLE, fault_code=FaultCode.NONE, message="Idle")
    win._on_telemetry_received("arm_a", resp_idle)
    assert win.arm_a_state_badge.text() == "Arm A: IDLE"

    # Fault status response -> Arm B: FAULT
    resp_fault = StatusResponse(state=ArmState.FAULT, fault_code=FaultCode.LOST_STEPS, message="Fault")
    win._on_telemetry_received("arm_b", resp_fault)
    assert win.arm_b_state_badge.text() == "Arm B: FAULT"
