"""Shared pytest fixtures and clean Qt/thread teardown for Collarms test suite."""

import gc
import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import pytest
from PySide6.QtWidgets import QApplication

from app.core.storage import reset_storage_instance


@pytest.fixture(autouse=True)
def isolated_xdg_storage(tmp_path, monkeypatch):
    """Isolate StorageManager XDG directories per test so real user config/history is untouched."""
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "xdg_config"))
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "xdg_data"))
    reset_storage_instance(None)
    yield
    reset_storage_instance(None)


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
