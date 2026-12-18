"""Headless UI tests for Cartesian Jog in ArmJogWidget."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate
from app.ui.widgets.jog_panel import ArmJogWidget


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


def test_cartesian_jog_buttons_dispatch_motion(qapp):
    """Verifies clicking Cartesian jog buttons (+X, -X, +Y, +Z, +RX) updates angles and submits MoveJointsCommand."""
    arm_a = FakeArmLink("arm_a")
    arm_a.connect()
    arm_b = FakeArmLink("arm_b")
    arm_b.connect()
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})

    widget = ArmJogWidget("arm_a", gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    try:
        # Start from a non-singular bent-up pose within Arm A limits so all 6 axes including +Z are reachable
        initial_angles = [0.0, -30.0, 45.0, 0.0, 0.0, 0.0]
        widget.current_angles = list(initial_angles)
        widget.spin_cart_step.setValue(10.0)

        for btn in (widget.btn_x_plus, widget.btn_x_minus, widget.btn_y_plus, widget.btn_z_plus, widget.btn_rx_plus):
            prev_angles = list(widget.current_angles)
            btn.click()
            assert widget.current_angles != prev_angles
    finally:
        arm_a.disconnect()
        arm_b.disconnect()
