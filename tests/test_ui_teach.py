"""Headless tests for TeachMode and CommandTableWidget."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.gate import CommandGate
from app.core.arm_link import FakeArmLink
from app.core.program import CommandActionType, MotionPathType, TwoLaneProgram
from app.ui.modes.teach_mode import TeachMode


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def teach_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    teach_mode = TeachMode(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    return teach_mode, gate, arm_a, arm_b


def test_teach_mode_structure(teach_setup):
    teach, gate, arm_a, arm_b = teach_setup
    assert teach.radio_arm_a.isChecked()
    assert not teach.radio_arm_b.isChecked()

    # Initial state: Edit and Retake start disabled
    assert not teach.btn_retake.isEnabled()
    assert not teach.btn_edit.isEnabled()

    # Add a Point to Arm A
    teach.add_point_btn.click()
    assert len(teach.program.arm_a_commands) == 1
    assert teach.program.arm_a_commands[0].action_type == CommandActionType.POINT

    # Add a Wait Action to Arm A
    teach.combo_action_type.setCurrentText("Wait")
    teach.spin_wait_sec.setValue(3.0)
    teach.add_action_btn.click()
    assert len(teach.program.arm_a_commands) == 2
    assert teach.program.arm_a_commands[1].action_type == CommandActionType.WAIT

    # Switch to Arm B and add a Point
    teach.radio_arm_b.setChecked(True)
    teach.add_point_btn.click()
    assert len(teach.program.arm_b_commands) == 1

    # Select Arm A point row and verify Retake & Edit become enabled
    teach.table_arm_a.setCurrentRow(0)
    assert teach.btn_retake.isEnabled()
    assert teach.btn_edit.isEnabled()

    # Select Arm A wait action row: Edit enabled, Retake disabled
    teach.table_arm_a.setCurrentRow(1)
    assert not teach.btn_retake.isEnabled()
    assert teach.btn_edit.isEnabled()
