"""Headless integration verification test for full Collarms application (--fake mode)."""

import os
import subprocess
import sys
import pytest


def test_collarms_headless_startup():
    """Verifies that collarms starts up, initializes all 6 modes, and runs cleanly offscreen."""
    env = os.environ.copy()
    env["QT_QPA_PLATFORM"] = "offscreen"
    env["PYTHONPATH"] = "."

    code = """
import sys
import os
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
from app.ui.main_window import MainWindow

orig_show = MainWindow.show
orig_show_max = MainWindow.showMaximized

def patched_show(self):
    orig_show(self)
    QTimer.singleShot(1000, QApplication.instance().quit)

def patched_show_max(self):
    orig_show_max(self)
    QTimer.singleShot(1000, QApplication.instance().quit)

MainWindow.show = patched_show
MainWindow.showMaximized = patched_show_max

# Force fake flag
sys.argv = ["collarms", "--fake"]

from app.main import main
sys.exit(main())
"""

    result = subprocess.run(
        [sys.executable, "-c", code],
        env=env,
        capture_output=True,
        text=True,
        timeout=15,
    )

    assert result.returncode == 0, f"App exited with code {result.returncode}. Stderr: {result.stderr}"
    assert "Initializing Collarms Control System" in result.stderr or "Initializing Collarms Control System" in result.stdout


def test_homing_and_telemetry_syncs_manual_jog_sliders():
    """Verifies that homing and incoming encoder telemetry directly update the manual jog sliders and badges."""
    from PySide6.QtWidgets import QApplication
    from app.core.arm_link import FakeArmLink
    from app.core.gate import CommandGate
    from app.core.protocol import PositionResponse
    from app.ui.main_window import MainWindow

    app = QApplication.instance() or QApplication([])

    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    window = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})

    jog_widget_a = window.manual_jog_mode.jog_panel.arm_a_widget

    # 1. Simulate moving J1 away from zero (e.g. 50 deg)
    jog_widget_a.joint_sliders[0].setValue(50)
    assert jog_widget_a.joint_sliders[0].value() == 50
    assert jog_widget_a.joint_val_labels[0].text() == "Cur: 50.0°"

    # 2. Trigger Homing on Arm A
    window.btn_home_a.click()
    assert jog_widget_a.joint_sliders[0].value() == 0
    assert jog_widget_a.joint_val_labels[0].text() == "Cur: 0.0°"

    # 3. Simulate another joint move, then Home All
    jog_widget_a.joint_sliders[1].setValue(-30)
    assert jog_widget_a.joint_sliders[1].value() == -30
    assert jog_widget_a.joint_val_labels[1].text() == "Cur: -30.0°"

    window.btn_home_all.click()
    assert jog_widget_a.joint_sliders[1].value() == -170
    assert jog_widget_a.joint_sliders[2].value() == 140
    assert jog_widget_a.joint_val_labels[1].text() == "Cur: -170.0°"

    # 4. Incoming encoder telemetry packet from physical robot or simulator MUST move sliders
    packet = PositionResponse(
        stepper_angles_deg=[15.0, -25.0, 35.0, -45.0, 55.0, -65.0],
        encoder_angles_deg=[15.0, -25.0, 35.0, -45.0, 55.0, -65.0],
    )
    window._on_telemetry_received("arm_a", packet)
    assert jog_widget_a.joint_sliders[0].value() == 15
    assert jog_widget_a.joint_sliders[1].value() == -25
    assert jog_widget_a.joint_val_labels[0].text() == "Cur: 15.0°"
    assert jog_widget_a.joint_val_labels[1].text() == "Cur: -25.0°"

