"""Headless tests for JogPanel and ManualJogMode."""

import os
import pytest

os.environ["QT_QPA_PLATFORM"] = "offscreen"

from PySide6.QtWidgets import QApplication
from app.core.gate import CommandGate
from app.core.arm_link import FakeArmLink
from app.ui.widgets.jog_panel import JogPanel
from app.ui.modes.manual_mode import ManualJogMode


@pytest.fixture(scope="session")
def qapp():
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def jog_setup(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    panel = JogPanel(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    mode = ManualJogMode(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    return panel, mode, gate, arm_a, arm_b


def test_jog_panel_structure(jog_setup):
    panel, mode, gate, arm_a, arm_b = jog_setup
    assert panel.arm_a_widget is not None
    assert panel.arm_b_widget is not None

    # Verify 6 joint controls for Arm A
    assert len(panel.arm_a_widget.joint_sliders) == 6
    assert len(panel.arm_a_widget.joint_val_labels) == 6
    assert len(panel.arm_a_widget.joint_goto_inputs) == 6

    # Test "Go to" button on Joint 1 of Arm A
    panel.arm_a_widget.joint_goto_inputs[0].setValue(45.0)
    panel.arm_a_widget.joint_goto_buttons[0].click()

    # Test Cartesian Jog button (+X)
    assert hasattr(panel.arm_a_widget, "btn_x_plus")
    panel.arm_a_widget.btn_x_plus.click()

    # Test Control Types: Symmetric Movement toggle
    assert hasattr(panel.arm_a_widget, "btn_symmetric")
    panel.arm_a_widget.btn_symmetric.click()
    assert panel.arm_a_widget.btn_symmetric.isChecked()


def test_manual_jog_mode_tabs(jog_setup):
    panel, mode, gate, arm_a, arm_b = jog_setup
    # Verify sub-tabs: Direct manual jog & Delta Teleop
    assert mode.sub_tabs.count() == 2
    assert mode.sub_tabs.tabText(0) == "Direct manual jog"
    assert mode.sub_tabs.tabText(1) == "Delta Teleop"


def test_jog_slider_button_sync_and_telemetry(jog_setup):
    panel, mode, gate, arm_a, arm_b = jog_setup
    widget_a = panel.arm_a_widget
    widget_b = panel.arm_b_widget

    # Initial state
    assert widget_a.joint_sliders[0].value() == 0
    assert "0.0°" in widget_a.joint_val_labels[0].text()

    # 1. Test Step + Button: Slider and Cur badge update, Target input is NOT overwritten
    widget_a.joint_step_spinboxes[0].setValue(10.0)
    widget_a.joint_goto_inputs[0].setValue(0.0)
    widget_a.joint_plus_buttons[0].click()
    assert widget_a.joint_sliders[0].value() == 10
    assert widget_a.joint_val_labels[0].text() == "Cur: 10.0°"
    assert widget_a.joint_goto_inputs[0].value() == 0.0  # Dedicated target input untouched!

    # 2. Test Step - Button
    widget_a.joint_minus_buttons[0].click()
    assert widget_a.joint_sliders[0].value() == 0
    assert widget_a.joint_val_labels[0].text() == "Cur: 0.0°"
    assert widget_a.joint_goto_inputs[0].value() == 0.0

    # 3. Test Slider Drag & Release: Updates Cur badge, leaves Target input untouched
    widget_a.joint_sliders[0].setValue(42)
    assert widget_a.joint_val_labels[0].text() == "Cur: 42.0°"
    assert widget_a.joint_goto_inputs[0].value() == 0.0  # Untouched

    # 4. Test Go To Button: Slider and Cur badge update to entered target
    assert widget_a.joint_sliders[0].minimum() == -200
    assert widget_a.joint_sliders[0].maximum() == 200
    assert widget_a.joint_sliders[1].minimum() == -170
    assert widget_a.joint_sliders[1].maximum() == 30
    assert widget_b.joint_sliders[1].minimum() == -170
    assert widget_b.joint_sliders[1].maximum() == 30
    assert widget_a.joint_sliders[2].minimum() == -140
    assert widget_a.joint_sliders[2].maximum() == 140

    widget_a.joint_goto_inputs[0].setValue(-195.0)
    widget_a.joint_goto_buttons[0].click()
    assert widget_a.joint_sliders[0].value() == -195
    assert widget_a.joint_val_labels[0].text() == "Cur: -195.0°"

    widget_a.joint_goto_inputs[1].setValue(-25.0)
    widget_a.joint_goto_buttons[1].click()
    assert widget_a.joint_sliders[1].value() == -25
    assert widget_a.joint_val_labels[1].text() == "Cur: -25.0°"
    assert widget_a.joint_goto_inputs[1].value() == -25.0

    # 5. Test Dedicated Home Arm Button in ArmJogWidget
    assert hasattr(widget_a, "btn_home_arm")
    widget_a.btn_home_arm.click()
    assert widget_a.joint_sliders[0].value() == 0
    assert widget_a.joint_sliders[1].value() == -170
    assert widget_a.joint_sliders[2].value() == 140
    assert widget_a.joint_val_labels[0].text() == "Cur: 0.0°"
    assert widget_a.joint_val_labels[1].text() == "Cur: -170.0°"
    assert widget_a.joint_val_labels[2].text() == "Cur: 140.0°"

    # 6. Test Overall Arm Jog Speed Modifier
    assert hasattr(widget_a, "slider_speed")
    assert hasattr(widget_a, "spin_speed")
    widget_a.spin_speed.setValue(15.0)
    assert widget_a.slider_speed.value() == 15

    # 7. Test Symmetric Movement: Follower arm matches leader arm joint angles identically
    widget_b.btn_symmetric.setChecked(True)
    # Move Arm A's J1 to 25.0°
    widget_a.joint_goto_inputs[0].setValue(25.0)
    widget_a.joint_goto_buttons[0].click()
    # Arm B's J1 should track identically: 25.0°
    assert widget_b.joint_sliders[0].value() == 25
    assert widget_b.joint_val_labels[0].text() == "Cur: 25.0°"

    # Move Arm A's J2 to 15.0°
    widget_a.joint_goto_inputs[1].setValue(15.0)
    widget_a.joint_goto_buttons[1].click()
    assert widget_b.joint_sliders[1].value() == 15
    assert widget_b.joint_val_labels[1].text() == "Cur: 15.0°"

    # 7. Test Telemetry Update: Updates Current Angle Badge and Slider Position
    widget_a.update_telemetry([15.4, -20.2, 45.0, 0.0, -90.0, 10.5])
    assert widget_a.joint_val_labels[0].text() == "Cur: 15.4°"
    assert widget_a.joint_val_labels[1].text() == "Cur: -20.2°"
    assert widget_a.joint_sliders[0].value() == 15
    assert widget_a.joint_sliders[1].value() == -20

    # 8. Test ManualJogMode.on_telemetry forwarding
    mode.on_telemetry("arm_a", [30.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert mode.jog_panel.arm_a_widget.joint_val_labels[0].text() == "Cur: 30.0°"
    assert mode.jog_panel.arm_a_widget.joint_sliders[0].value() == 30


def test_direct_jog_gripper_close_pct_and_yaml_persistence(qapp, tmp_path):
    """Verify Close Gripper button, % spinbox, Open button, and YAML close_target_pct round-trip."""
    from app.core.storage import StorageManager, get_storage, reset_storage_instance
    from app.ui.modes.manual_mode import ManualJogMode

    reset_storage_instance(StorageManager(config_dir=tmp_path, data_dir=tmp_path))
    try:
        arm_a = FakeArmLink("arm_a")
        arm_b = FakeArmLink("arm_b")
        arm_a.connect()
        arm_b.connect()
        gate = CommandGate({"arm_a": arm_a, "arm_b": arm_b})

        mode = ManualJogMode(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
        widget_a = mode.jog_panel.arm_a_widget

        assert widget_a.spin_gripper_close_pct.value() == 15
        widget_a.spin_gripper_close_pct.setValue(24)
        cfg = get_storage().load_config()
        assert cfg["arms"]["arm_a"]["gripper"]["close_target_pct"] == 24

        widget_a.btn_close_gripper.click()
        assert arm_a.gripper_position == 24
        assert widget_a.lbl_gripper_pos.text() == "24%"

        widget_a.btn_open_gripper.click()
        assert arm_a.gripper_position == 100
        assert widget_a.lbl_gripper_pos.text() == "100%"

        # Reload against updated YAML -> picks up edited YAML value
        mode2 = ManualJogMode(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
        assert mode2.jog_panel.arm_a_widget.spin_gripper_close_pct.value() == 24
    finally:
        reset_storage_instance(None)

