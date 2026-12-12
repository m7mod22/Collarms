"""Tests for Mode 6: Show & Hide Settings Mode and TwinViewWidget."""

import os
import pytest
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from app.core.arm_link import FakeArmLink
from app.core.gate import CommandGate
from app.ui.main_window import MainWindow
from app.ui.widgets.twin_view import TwinViewWidget


@pytest.fixture(scope="session")
def qapp():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    return app


@pytest.fixture
def window_fixture(qapp):
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})
    win = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    win.show()
    return win


def test_twin_view_widget(qapp, window_fixture):
    win = window_fixture
    twin = win.twin_view
    assert isinstance(twin, TwinViewWidget)

    # Test clearance and angles
    twin.canvas.set_joint_angles("arm_a", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    twin.canvas.set_joint_angles("arm_b", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert twin.canvas.clearance_mm > 0.0
    assert twin.canvas.collision_status in ("Far", "Close", "Almost collided")

    # Verify paintEvent executes cleanly in offscreen mode
    twin.canvas.repaint()


def test_show_hide_ros2_toggle(qapp, window_fixture):
    win = window_fixture
    show_hide = win.show_hide_mode

    # Initial state: ROS2 shown (split screen)
    assert win.twin_view.isVisible() is True
    assert show_hide.radio_ros_show.isChecked() is True

    # Hide ROS2 twin
    show_hide.radio_ros_hide.setChecked(True)
    assert win.twin_view.isVisible() is False
    # Teach layout adapts to Horizontal (side-by-side)
    assert win.teach_mode.content_splitter.orientation() == Qt.Horizontal

    # Show ROS2 twin again
    show_hide.radio_ros_show.setChecked(True)
    assert win.twin_view.isVisible() is True
    # Teach layout adapts to Vertical (stacked)
    assert win.teach_mode.content_splitter.orientation() == Qt.Vertical


def test_show_hide_terminal_preferences(qapp, window_fixture):
    win = window_fixture
    show_hide = win.show_hide_mode

    # Initially in Monitor tab (index 0) with 4 terminals
    win.mode_tabs.setCurrentIndex(0)
    assert win.terminal_preference == "four"
    assert win.terminal_panel.isVisible() is True
    assert win.terminal_panel.top_a_container.isVisible() is True

    # Switch to 2 terminals (data receivers only)
    show_hide.radio_term_2.setChecked(True)
    assert win.terminal_preference == "two"
    assert win.terminal_panel.isVisible() is True
    assert win.terminal_panel.top_a_container.isVisible() is False
    assert win.terminal_panel.bot_a_container.isVisible() is True

    # Switch to Teach mode (tab 2): terminals must auto-hide
    win.mode_tabs.setCurrentIndex(2)
    assert win.terminal_panel.isVisible() is False

    # Switch back to Monitor mode (tab 0): terminals restored according to preference (2 terminals)
    win.mode_tabs.setCurrentIndex(0)
    assert win.terminal_panel.isVisible() is True
    assert win.terminal_panel.top_a_container.isVisible() is False

    # Reset to defaults
    show_hide.btn_reset_defaults.click()
    assert win.terminal_preference == "four"
    assert win.twin_view.isVisible() is True


def test_options_safety_expert_mode(qapp, window_fixture):
    from unittest.mock import patch
    from PySide6.QtWidgets import QMessageBox
    from app.core.gate import SafetyState

    win = window_fixture
    opts = win.show_hide_mode
    jog_a = win.manual_jog_mode.jog_panel.arm_a_widget

    # Expert Mode selector is removed from Manual Jog panel and lives in Options -> Safety Options
    assert not hasattr(jog_a, "combo_jog_mode")
    assert opts.sub_tabs.tabText(1) == "Safety Options"
    assert opts.expert_mode_chk.isChecked() is False
    assert win.gate.is_expert_mode_enabled is False

    # Hover tooltip documents all permissions granted by Expert Mode
    tip = opts.expert_mode_chk.toolTip()
    assert "Live Slider Drag" in tip
    assert "Danger Zone" in tip
    assert "Warning Popups" in tip

    # Nested boxes are enabled and can be checked directly even when master Expert Mode starts unchecked
    assert opts.expert_live_drag_chk.isEnabled()
    assert opts.expert_skip_danger_chk.isEnabled()
    assert opts.expert_suppress_warn_chk.isEnabled()
    opts.expert_live_drag_chk.setChecked(True)
    assert win.gate.is_expert_live_drag_enabled is True
    assert opts.expert_mode_chk.isChecked() is True
    opts.expert_live_drag_chk.setChecked(False)
    assert win.gate.is_expert_live_drag_enabled is False
    assert opts.expert_mode_chk.isChecked() is False

    # Master toggle ON checks all 3 sub-capabilities
    opts.expert_mode_chk.setChecked(True)
    assert win.gate.is_expert_mode_enabled is True
    assert opts.expert_live_drag_chk.isEnabled() and opts.expert_live_drag_chk.isChecked()
    assert opts.expert_skip_danger_chk.isEnabled() and opts.expert_skip_danger_chk.isChecked()
    assert opts.expert_suppress_warn_chk.isEnabled() and opts.expert_suppress_warn_chk.isChecked()

    # Disable only 'skip_danger_confirm' -> DANGER confirmation returns while live_drag & suppress_warnings remain ON
    opts.expert_skip_danger_chk.setChecked(False)
    assert win.gate.is_expert_live_drag_enabled is True
    assert win.gate.is_expert_skip_danger_confirm_enabled is False
    assert win.gate.is_expert_suppress_warnings_enabled is True

    win.gate.set_collision_predictor(lambda arm, q: (SafetyState.DANGER, 75.0))
    with patch.object(QMessageBox, "question", return_value=QMessageBox.No) as mock_q, patch.object(
        QMessageBox, "warning"
    ) as mock_w:
        jog_a.joint_goto_inputs[0].setValue(10.0)
        jog_a._goto_joint(1)
        assert mock_q.called is True

        # Re-enable skip_danger_confirm -> DANGER confirmation skipped again
        opts.expert_skip_danger_chk.setChecked(True)
        mock_q.reset_mock()
        jog_a.joint_goto_inputs[0].setValue(12.0)
        jog_a._goto_joint(1)
        assert mock_q.called is False

        # Collision STOP still blocks via gate, quietly when suppress_warnings is ON
        win.gate.set_collision_predictor(lambda arm, q: (SafetyState.STOP, 20.0))
        jog_a.joint_goto_inputs[0].setValue(20.0)
        jog_a._goto_joint(1)
        assert mock_w.called is False

        # Disable suppress_warnings -> warning popup appears on collision STOP
        opts.expert_suppress_warn_chk.setChecked(False)
        jog_a.joint_goto_inputs[0].setValue(25.0)
        jog_a._goto_joint(1)
        assert mock_w.called is True

    opts.expert_mode_chk.setChecked(False)
    assert win.gate.is_expert_mode_enabled is False
    assert opts.expert_live_drag_chk.isEnabled() and not opts.expert_live_drag_chk.isChecked()

    # Live slider drag: Danger confirmation (Yes/No + once per drag) and Collision warning + suppression
    from unittest.mock import patch
    from PySide6.QtWidgets import QMessageBox
    from app.core.gate import SafetyState

    opts.expert_live_drag_chk.setChecked(True)
    opts.expert_skip_danger_chk.setChecked(False)
    opts.expert_suppress_warn_chk.setChecked(False)

    # 1. DANGER zone while dragging: Cancel ("No") prompts once and reverts slider
    win.gate.set_collision_predictor(lambda arm, q: (SafetyState.DANGER, 75.0))
    jog_a.joint_sliders[0].blockSignals(True)
    jog_a.joint_sliders[0].setValue(0)
    jog_a.joint_sliders[0].blockSignals(False)
    jog_a.current_angles[0] = 0.0
    with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.No) as mock_q:
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(30)
        jog_a._flush_expert_drag()
        assert mock_q.call_count == 1
        assert jog_a.joint_sliders[0].value() == 0

    # 2. DANGER zone while dragging: Confirm ("Yes") prompts once per drag, no re-prompt on continued drag
    with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes) as mock_q:
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(30)
        jog_a._flush_expert_drag()
        jog_a.joint_sliders[0].setValue(35)
        jog_a._flush_expert_drag()
        assert mock_q.call_count == 1
        assert jog_a.joint_sliders[0].value() == 35

    # 3. STOP (Collision Predicted) while dragging: blocks, reverts slider, shows warning once per drag
    win.gate.set_collision_predictor(lambda arm, q: (SafetyState.STOP, 20.0))
    with patch.object(QMessageBox, "warning") as mock_w:
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(45)
        jog_a._flush_expert_drag()
        jog_a.joint_sliders[0].setValue(50)
        jog_a._flush_expert_drag()
        assert mock_w.call_count == 1
        assert jog_a.joint_sliders[0].value() == 35

    # 4. Suppress Blocking Warning Popups ON: STOP still blocks and reverts, with 0 popups
    opts.expert_suppress_warn_chk.setChecked(True)
    with patch.object(QMessageBox, "warning") as mock_w:
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(45)
        jog_a._flush_expert_drag()
        assert mock_w.call_count == 0
        assert jog_a.joint_sliders[0].value() == 35

    # 5. Live drag clamps immediately to max Danger Zone edge (never jumps to 120/180 limit)
    opts.expert_skip_danger_chk.setChecked(True)
    opts.expert_suppress_warn_chk.setChecked(True)
    win.gate.set_collision_predictor(
        lambda arm, q: (
            (SafetyState.STOP, 35.0)
            if q[0] > 42.0
            else ((SafetyState.DANGER, 65.0) if q[0] > 25.0 else (SafetyState.SAFE, 160.0))
        )
    )
    jog_a._on_slider_released(1)
    jog_a.joint_sliders[0].blockSignals(True)
    jog_a.joint_sliders[0].setValue(0)
    jog_a.joint_sliders[0].blockSignals(False)
    jog_a.current_angles[0] = 0.0
    jog_a._on_slider_pressed(1)
    jog_a.joint_sliders[0].setValue(120)
    assert jog_a.joint_sliders[0].value() == 42
    assert jog_a.current_angles[0] == 42.0
    jog_a._flush_expert_drag()
    assert jog_a.joint_sliders[0].value() == 42

    # 6. Modal popup releases slider pressed/grab state so slider cannot move without holding mouse
    opts.expert_skip_danger_chk.setChecked(False)
    jog_a._on_slider_released(1)
    jog_a.joint_sliders[0].blockSignals(True)
    jog_a.joint_sliders[0].setValue(0)
    jog_a.joint_sliders[0].blockSignals(False)
    jog_a.current_angles[0] = 0.0
    with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.No) as mock_q:
        jog_a.joint_sliders[0].setSliderDown(True)
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(30)
        assert jog_a.joint_sliders[0].isSliderDown() is True
        jog_a._flush_expert_drag()
        assert mock_q.call_count == 1
        assert jog_a.joint_sliders[0].isSliderDown() is False
        assert jog_a._active_dragging_joint is None
        assert jog_a.joint_sliders[0].value() == 0

    with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Yes) as mock_q:
        jog_a.joint_sliders[0].setSliderDown(True)
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(30)
        assert jog_a.joint_sliders[0].isSliderDown() is True
        jog_a._flush_expert_drag()
        assert mock_q.call_count == 1
        assert jog_a.joint_sliders[0].isSliderDown() is False
        assert jog_a._active_dragging_joint is None

    win.gate.set_collision_predictor(None)


def test_scroll_areas_dark_palette_no_white_framing(qapp, window_fixture):
    from PySide6.QtGui import QPalette
    from PySide6.QtWidgets import QScrollArea
    from app.ui.theme import DARK_BG

    win = window_fixture
    assert qapp.palette().color(QPalette.ColorRole.Window).name() == DARK_BG

    win.mode_tabs.setCurrentWidget(win.manual_jog_mode)
    qapp.processEvents()

    scrolls = win.manual_jog_mode.findChildren(QScrollArea)
    assert len(scrolls) >= 2
    for scroll in scrolls:
        vp = scroll.viewport()
        assert vp.palette().color(QPalette.ColorRole.Window).name() == DARK_BG

    sb = scrolls[0].verticalScrollBar()
    sb.setValue(sb.maximum())
    qapp.processEvents()
    sb.setValue(0)
    qapp.processEvents()

    img = win.manual_jog_mode.jog_panel.grab().toImage()
    # Verify outer background edge stays dark (no white framing artifacts)
    edge_color = img.pixelColor(2, 2)
    assert edge_color.red() < 60 and edge_color.green() < 60 and edge_color.blue() < 60


def test_normal_mode_slider_midmove_gate_and_revert(qapp, window_fixture):
    """In Normal Mode, dragging a slider while arm is mid-flight still enforces gate and reverts cleanly on STOP."""
    from unittest.mock import patch
    from PySide6.QtWidgets import QMessageBox
    from app.core.gate import SafetyState

    win = window_fixture
    opts = win.show_hide_mode
    jog_a = win.manual_jog_mode.jog_panel.arm_a_widget

    opts.predictive_guard_chk.setChecked(True)
    opts.expert_live_drag_chk.setChecked(False)
    opts.expert_suppress_warn_chk.setChecked(False)

    # First move to 20 deg is SAFE; any move past 42 deg hits STOP
    win.gate.set_collision_predictor(
        lambda arm, q: (SafetyState.STOP, 25.0) if q[0] > 42.0 else (SafetyState.SAFE, 200.0)
    )

    jog_a.joint_sliders[0].blockSignals(True)
    jog_a.joint_sliders[0].setValue(0)
    jog_a.joint_sliders[0].blockSignals(False)
    jog_a.current_angles[0] = 0.0

    # 1. Start normal-mode drag to 20 deg -> accepted
    jog_a._on_slider_pressed(1)
    jog_a.joint_sliders[0].setValue(20)
    jog_a._on_slider_released(1)
    assert jog_a.current_angles[0] == 20.0

    # 2. Simulate mid-flight telemetry at 5 deg, then immediately drag slider to colliding 80 deg
    jog_a.update_telemetry([5.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert jog_a.joint_sliders[0].value() == 5

    with patch.object(QMessageBox, "warning") as mock_w:
        jog_a._on_slider_pressed(1)
        jog_a.joint_sliders[0].setValue(80)
        # During normal drag preview updates label, before release
        assert jog_a.joint_sliders[0].value() == 80
        jog_a._on_slider_released(1)
        assert mock_w.call_count == 1
        # Must revert both slider and current_angles back to pre-drag 5 deg (NOT stuck at 80!)
        assert jog_a.joint_sliders[0].value() == 5
        assert jog_a.current_angles[0] == 5.0
        assert jog_a.joint_val_labels[0].text() == "Cur: 5.0°"

    win.gate.set_collision_predictor(None)


