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
