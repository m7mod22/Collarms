"""Headless tests for RunProgramMode."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.gate import CommandGate
from app.core.arm_link import FakeArmLink
from app.core.program import CommandActionType, ProgramCommand, TwoLaneProgram
from app.ui.modes.run_mode import RunProgramMode


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def run_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    mode = RunProgramMode(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    return mode, gate, arm_a, arm_b


def test_run_mode_controls(run_setup):
    mode, gate, arm_a, arm_b = run_setup
    assert hasattr(mode, "btn_start")
    assert hasattr(mode, "btn_pause")
    assert hasattr(mode, "btn_resume")
    assert hasattr(mode, "btn_stop")
    assert hasattr(mode, "chk_loop")
    assert hasattr(mode, "lbl_cycle")

    # Create and load a test program
    prog = TwoLaneProgram(name="TestRunProg")
    prog.add_command("arm_a", ProgramCommand(action_type=CommandActionType.WAIT, wait_seconds=0.1))
    prog.add_command("arm_b", ProgramCommand(action_type=CommandActionType.WAIT, wait_seconds=0.1))

    mode.load_program_object(prog)
    assert mode.runner.program is not None
    assert mode.table_widget.list_arm_a.count() == 1
    assert mode.table_widget.list_arm_b.count() == 1

    # Verify loop checkbox toggles runner loop flag
    mode.chk_loop.setChecked(True)
    assert mode.runner.loop is True
    mode.chk_loop.setChecked(False)
    assert mode.runner.loop is False
