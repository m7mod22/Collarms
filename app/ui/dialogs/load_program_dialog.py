"""Load Program Dialog."""

from __future__ import annotations

from typing import Optional

from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QLabel,
    QListWidget,
    QMessageBox,
    QVBoxLayout,
    QWidget,
)

from app.core.storage import StorageManager


class LoadProgramDialog(QDialog):
    """Dialog displaying stored programs for loading into Teach or Run mode."""

    def __init__(self, storage: Optional[StorageManager] = None, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.storage = storage or StorageManager()
        self.setWindowTitle("Load Program")
        self.resize(360, 320)

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("Select a stored program to load:"))

        self.list_widget = QListWidget()
        programs = [p.name for p in self.storage.list_programs()]
        self.list_widget.addItems(programs)
        if programs:
            self.list_widget.setCurrentRow(0)
        layout.addWidget(self.list_widget)

        buttons = QDialogButtonBox(QDialogButtonBox.Open | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self._validate_and_accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _validate_and_accept(self) -> None:
        item = self.list_widget.currentItem()
        if not item or not item.text():
            QMessageBox.warning(self, "No Selection", "Please select a program from the list.")
            return
        self.accept()

    def get_selected_program(self) -> Optional[str]:
        item = self.list_widget.currentItem()
        return item.text() if item else None
