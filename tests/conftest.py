"""Shared pytest fixtures and clean Qt/thread teardown for Collarms test suite."""

import gc
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtWidgets import QApplication


@pytest.fixture(autouse=True)
def cleanup_qt_widgets_and_threads():
    """Ensure top-level Qt widgets and background threads are closed after each test."""
    yield
    app = QApplication.instance()
    if app is not None:
        for widget in list(app.topLevelWidgets()):
            try:
                widget.close()
                widget.deleteLater()
            except Exception:
                pass
        app.processEvents()
    gc.collect()
    if app is not None:
        app.processEvents()
