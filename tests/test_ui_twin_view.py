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
