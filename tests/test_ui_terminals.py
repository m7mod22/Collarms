"""Headless test for QuadTerminalPanel."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.gate import CommandGate, StreamChannel
from app.core.arm_link import FakeArmLink
from app.ui.widgets.terminal_panel import QuadTerminalPanel


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def terminal_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    panel = QuadTerminalPanel(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    return panel, gate


def test_quad_terminal_structure(terminal_setup):
    panel, gate = terminal_setup
    assert panel.term_top_a is not None
    assert panel.term_top_b is not None
    assert panel.term_bottom_a is not None
    assert panel.term_bottom_b is not None

    # Test sending command from Top Arm A
    panel.input_top_a.setText("PING")
    panel.btn_send_a.click()
    # Check that text was submitted
    assert panel.input_top_a.text() == ""

    # Test filter toggles on Bottom Arm A
    assert "ENC" in panel.filter_checks_a
    panel.filter_checks_a["ENC"].setChecked(False)  # hide ENC
    panel.btn_unhide_a.click()
    assert panel.filter_checks_a["ENC"].isChecked()  # unhide all restores it
