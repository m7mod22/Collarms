"""Headless UI tests for ManualJogMode 'Delta Teleop' tab and DeltaTeleopPanel."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from PySide6.QtWidgets import QApplication

from app.core.arm_link import BaseArmLink
from app.core.gate import CommandGate
from app.core.protocol import ArmState, CommandType, DeltaControllerResponse, GripperCommand
from app.core.storage import StorageManager, reset_storage_instance
from app.ui.modes.manual_mode import ManualJogMode


@pytest.fixture(scope="module")
def qt_app():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture(autouse=True)
def isolated_storage(tmp_path):
    reset_storage_instance(StorageManager(config_dir=tmp_path, data_dir=tmp_path))
    yield
    reset_storage_instance(None)


class MockArmLink(BaseArmLink):
    def __init__(self, arm_name: str) -> None:
        super().__init__(arm_name)
        self._connected = True
        self.state = ArmState.IDLE
        self.current_angles = [0.0, -25.0, 50.0, 0.0, 0.0, 0.0]
        self.sent: list[CommandType] = []

    def connect(self) -> bool:
        return True

    def disconnect(self) -> None:
        self._connected = False

    def send(self, command: CommandType) -> bool:
        self.sent.append(command)
        return True


def test_delta_teleop_tab_replaces_placeholder(qt_app):
    links = {"arm_a": MockArmLink("arm_a"), "arm_b": MockArmLink("arm_b")}
    gate = CommandGate(arm_links=links)
    mode = ManualJogMode(gate=gate, arm_links=links)

    tab_names = [mode.sub_tabs.tabText(i) for i in range(mode.sub_tabs.count())]
    assert "Direct manual jog" in tab_names
    assert "Delta Teleop" in tab_names
    assert "Two-arm mimic manual jog" not in tab_names


def test_delta_teleop_panel_controls_and_telemetry(qt_app):
    links = {"arm_a": MockArmLink("arm_a"), "arm_b": MockArmLink("arm_b")}
    gate = CommandGate(arm_links=links)
    mode = ManualJogMode(gate=gate, arm_links=links)
    panel = mode.delta_teleop_panel

    # Speed modifier sync (% slider, % spin, and deg/s numeric speed)
    panel.speed_slider.setValue(45)
    assert panel.speed_spin.value() == 45
    assert panel.controller.speed_modifier_pct == pytest.approx(45.0)
    assert panel.speed_deg_spin.value() == pytest.approx(27.0, abs=0.2)

    panel.speed_deg_spin.setValue(36.0)
    assert panel.speed_spin.value() == 60
    assert panel.speed_slider.value() == 60
    assert panel.controller.speed_modifier_pct == pytest.approx(60.0)

    # UI must not expose manual zero/origin or manual gripper toggle buttons (hardware-driven)
    card_a = panel.arm_cards["arm_a"]
    assert not hasattr(panel, "zero_all_btn")
    assert not hasattr(card_a, "set_zero_btn")
    assert not hasattr(card_a, "gripper_toggle_btn")

    # Per-arm Gripper close target sync (configured in UI, actuated by physical Gripper btn)
    card_a.close_target_slider.setValue(22)
    assert card_a.close_target_spin.value() == 22

    # Start & End Operation buttons update session state & badges
    assert panel.session_badge.text() == "IDLE"
    panel.start_btn.click()
    assert panel.controller.session_active is True
    assert panel.session_badge.text() == "RUNNING"

    # Incoming CTRL packet with pen Gripper + Clutch buttons actuates gripper & re-zeros cleanly
    mode.on_controller_telemetry(
        "arm_a",
        DeltaControllerResponse(
            raw_adc=[512, 512, 512, 550, 470, 1023],
            clutch_pressed=True,
            gripper_pressed=True,
            op_pressed=False,
            seq=1,
        ),
    )
    grip_cmds = [c for c in links["arm_a"].sent if isinstance(c, GripperCommand)]
    assert len(grip_cmds) == 1
    assert grip_cmds[0].position == 22
    assert "CLOSED" in card_a.gripper_state_badge.text()
    assert panel.session_badge.text() == "CLUTCH PAUSED"
    assert "CLUTCH: PAUSED" in card_a.clutch_pill.text()
    assert "2.50x" in card_a.scale_label.text()

    panel.end_btn.click()
    assert panel.controller.session_active is False
    assert panel.session_badge.text() == "IDLE"


def test_delta_teleop_operation_history_drawer_and_persistence(qt_app):
    links = {"arm_a": MockArmLink("arm_a"), "arm_b": MockArmLink("arm_b")}
    gate = CommandGate(arm_links=links)
    mode = ManualJogMode(gate=gate, arm_links=links)
    panel = mode.delta_teleop_panel

    # Starts collapsed with 0 operations
    assert panel.history_toggle_btn.isChecked() is False
    assert panel.history_drawer.isVisibleTo(panel) is False
    assert "0 Operations" in panel.history_toggle_btn.text()

    # Open drawer
    panel.history_toggle_btn.click()
    assert panel.history_toggle_btn.isChecked() is True
    assert panel.history_drawer.isHidden() is False

    # Complete 2 operations -> recorded with date, time, and duration
    panel.start_btn.click()
    panel.end_btn.click()
    panel.start_btn.click()
    panel.end_btn.click()

    assert "2 Operations" in panel.history_toggle_btn.text()
    assert "Total Operations: 2" in panel.history_summary_label.text()
    assert panel.history_table.rowCount() == 2
    assert panel.history_table.item(0, 0).text() == "#2"
    assert panel.history_table.item(1, 0).text() == "#1"
    assert "-" in panel.history_table.item(0, 1).text()  # YYYY-MM-DD date
    assert ":" in panel.history_table.item(0, 2).text()  # HH:MM:SS - HH:MM:SS

    # Reload panel against same isolated storage -> history persists
    mode2 = ManualJogMode(gate=gate, arm_links=links)
    panel2 = mode2.delta_teleop_panel
    assert len(panel2.controller.operation_history) == 2
    assert panel2.history_table.rowCount() == 2

    # Clear history removes rows & stored log
    panel2.clear_history_btn.click()
    assert len(panel2.controller.operation_history) == 0
    assert panel2.history_table.rowCount() == 0
    assert "0 Operations" in panel2.history_toggle_btn.text()
