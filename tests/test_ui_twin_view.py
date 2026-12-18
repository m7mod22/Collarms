"""Tests for TwinViewWidget (Path A: Native 3D Viewport + Optional Companion RViz)."""

from __future__ import annotations

import os
import sys
from unittest.mock import MagicMock, patch

from PySide6.QtWidgets import QApplication

from app.ui.widgets.twin_view import TwinCanvas, TwinViewWidget


def test_twin_view_widget_initialization():
    """Verifies that TwinViewWidget initializes cleanly with stacked viewports."""
    app = QApplication.instance() or QApplication(sys.argv)
    widget = TwinViewWidget()

    assert widget._rviz_process is None
    assert widget._ext_rviz_process is None
    assert widget.btn_rviz.text() == "Start ROS 2 Workspace"
    assert widget.btn_ext_rviz.text() == "Launch External RViz2"
    assert not widget.btn_ext_rviz.isHidden()
    assert widget.btn_view_2d.isHidden()
    assert widget.stack.currentIndex() == 0  # 3D Viewport mounted by default

    # Switch to 2D view
    widget._set_view_mode("2d")
    assert widget.stack.currentIndex() == 1

    # Switch back to 3D view
    widget._set_view_mode("3d")
    assert widget.stack.currentIndex() == 0


def test_twin_view_telemetry_forwarding():
    """Verifies that telemetry updates forward angles and compute end-effector positions."""
    app = QApplication.instance() or QApplication(sys.argv)
    widget = TwinViewWidget()

    test_angles = [15.0, -20.0, 45.0, 0.0, 30.0, -10.0]
    widget.on_telemetry("arm_a", test_angles)
    assert widget.canvas_2d.angles_a == test_angles
    assert "Arm A EE:" in widget.lbl_pose_a.text()

    widget.on_telemetry("arm_b", test_angles)
    assert widget.canvas_2d.angles_b == test_angles
    assert "Arm B EE:" in widget.lbl_pose_b.text()


def test_twin_view_workspace_lifecycle():
    """Verifies that starting and stopping the ROS 2 workspace manages state correctly."""
    app = QApplication.instance() or QApplication(sys.argv)
    widget = TwinViewWidget()
    assert widget._rviz_process is None
    assert widget.btn_rviz.text() == "Start ROS 2 Workspace"

    mock_proc = MagicMock()
    mock_proc.pid = 12345
    mock_proc.poll.return_value = None

    with patch("subprocess.Popen", return_value=mock_proc):
        widget._start_workspace()
        assert widget._rviz_process is not None
        assert widget.btn_rviz.text() == "Stop ROS 2 Workspace"
        assert "Active" in widget.lbl_status.text()

    with patch("os.killpg") as mock_killpg, patch("os.getpgid", return_value=12345):
        widget._stop_workspace()
        assert widget._rviz_process is None
        assert widget.btn_rviz.text() == "Start ROS 2 Workspace"
        assert "Offline" in widget.lbl_status.text()
        mock_killpg.assert_called_once()


def test_twin_view_external_rviz_toggle():
    """Verifies that the standalone external RViz launcher toggles on and off."""
    app = QApplication.instance() or QApplication(sys.argv)
    widget = TwinViewWidget()
    assert widget._ext_rviz_process is None
    assert widget.btn_ext_rviz.text() == "Launch External RViz2"

    mock_rviz_proc = MagicMock()
    mock_rviz_proc.pid = 67890
    mock_rviz_proc.poll.return_value = None

    with patch("subprocess.Popen", return_value=mock_rviz_proc):
        widget._toggle_external_rviz()
        assert widget._ext_rviz_process is not None
        assert widget.btn_ext_rviz.text() == "Close External RViz2"

    widget._toggle_external_rviz()
    mock_rviz_proc.terminate.assert_called_once()
    assert widget._ext_rviz_process is None
    assert widget.btn_ext_rviz.text() == "Launch External RViz2"


def test_main_window_auto_starts_and_stops_ros2_workspace():
    """Verifies MainWindow auto-starts ROS 2 on launch and stops it on button click or window close."""
    from app.core.arm_link import FakeArmLink
    from app.core.gate import CommandGate
    from app.ui.main_window import MainWindow

    app = QApplication.instance() or QApplication(sys.argv)
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate(arm_links={"arm_a": arm_a, "arm_b": arm_b})

    mock_proc = MagicMock()
    mock_proc.pid = 54321
    mock_proc.poll.return_value = None

    with patch("subprocess.Popen", return_value=mock_proc):
        win = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b}, auto_start_ros2=True)
        app.processEvents()  # Execute QTimer.singleShot(0, ...)
        assert win.twin_view._rviz_process is mock_proc
        assert win.twin_view.btn_rviz.text() == "Stop ROS 2 Workspace"
        assert "Active" in win.twin_view.lbl_status.text()

        # 1. Stop via the Stop/Close ROS 2 Workspace button
        with patch("os.killpg") as mock_killpg, patch("os.getpgid", return_value=54321):
            win.twin_view.btn_rviz.click()
            assert win.twin_view._rviz_process is None
            assert win.twin_view.btn_rviz.text() == "Start ROS 2 Workspace"
            mock_killpg.assert_called_once()

        # 2. Restart and verify closing the program stops ROS 2 automatically
        win.twin_view.btn_rviz.click()
        assert win.twin_view._rviz_process is mock_proc
        with patch("os.killpg") as mock_killpg_close, patch("os.getpgid", return_value=54321):
            win.close()
            assert win.twin_view._rviz_process is None
            mock_killpg_close.assert_called_once()


def test_twin_view_robot_vs_camera_toggle():
    """Verify TwinViewWidget toggles cleanly between Robot 3D view and Camera view."""
    app = QApplication.instance() or QApplication(sys.argv)
    widget = TwinViewWidget()
    try:
        assert widget.is_camera_mode() is False
        assert widget.stack.currentIndex() == 0
        assert widget.btn_view_robot.isChecked() is True
        assert widget.btn_view_camera.isChecked() is False

        widget.set_camera_port("/dev/video3")
        assert widget.camera_view.camera_port == "/dev/video3"

        # Toggle to Camera view via header button
        widget.btn_view_camera.click()
        assert widget.is_camera_mode() is True
        assert widget.stack.currentIndex() == 2
        assert widget.btn_view_camera.isChecked() is True
        assert widget.camera_view.is_streaming is True
        assert "/dev/video3" in widget.camera_view._status_lbl.text()

        # Toggle back to Robot view
        widget.btn_view_robot.click()
        assert widget.is_camera_mode() is False
        assert widget.stack.currentIndex() == 0
        assert widget.btn_view_robot.isChecked() is True
        assert widget.camera_view.is_streaming is False
    finally:
        widget.close()


def test_camera_mode_maximize_and_minimize_fullscreen():
    """Verify Camera mode Maximize enters full screen and Minimize / Robot toggle restores layout."""
    from app.core.arm_link import FakeArmLink
    from app.core.gate import CommandGate
    from app.ui.main_window import MainWindow

    app = QApplication.instance() or QApplication(sys.argv)
    arm_a = FakeArmLink("arm_a")
    arm_b = FakeArmLink("arm_b")
    gate = CommandGate({"arm_a": arm_a, "arm_b": arm_b})
    win = MainWindow(gate=gate, arm_links={"arm_a": arm_a, "arm_b": arm_b})
    try:
        tv = win.twin_view
        # Maximize button stays hidden in Robot mode
        assert tv.btn_camera_fullscreen.isVisible() is False
        assert tv.is_camera_fullscreen() is False

        # Switch to Camera mode -> Maximize button appears
        tv.btn_view_camera.click()
        assert tv.is_camera_mode() is True
        assert tv.btn_camera_fullscreen.isHidden() is False
        assert tv.btn_camera_fullscreen.text() == "Maximize"

        # Click Maximize -> enters full screen, hides tabs/terminals/footer, switches text to Minimize
        tv.btn_camera_fullscreen.click()
        app.processEvents()
        assert tv.is_camera_fullscreen() is True
        assert win.isFullScreen() is True
        assert tv.btn_camera_fullscreen.text() == "Minimize"
        assert win.mode_tabs.isHidden() is True
        assert win.terminal_panel.isHidden() is True
        assert tv.footer_bar.isHidden() is True

        # Click Minimize -> exits full screen and restores normal layout
        tv.btn_camera_fullscreen.click()
        app.processEvents()
        assert tv.is_camera_fullscreen() is False
        assert win.isFullScreen() is False
        assert tv.btn_camera_fullscreen.text() == "Maximize"
        assert win.mode_tabs.isHidden() is False
        assert win.terminal_panel.isHidden() is False
        assert tv.footer_bar.isHidden() is False

        # Maximize again, then switch back to Robot view -> automatically minimizes out of fullscreen
        tv.btn_camera_fullscreen.click()
        app.processEvents()
        assert tv.is_camera_fullscreen() is True
        tv.btn_view_robot.click()
        app.processEvents()
        assert tv.is_camera_mode() is False
        assert tv.is_camera_fullscreen() is False
        assert win.isFullScreen() is False
        assert tv.btn_camera_fullscreen.isHidden() is True
        assert win.mode_tabs.isHidden() is False
    finally:
        win.close()

