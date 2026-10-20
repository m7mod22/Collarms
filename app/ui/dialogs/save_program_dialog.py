"""Save Program Dialog."""

from __future__ import annotations

from typing import Optional

from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QVBoxLayout,
    QWidget,
)

from app.core.storage import StorageManager


class SaveProgramDialog(QDialog):
    """Dialog prompting for program name with duplicate-name confirmation."""

    def __init__(
        self,
        existing_name: str = "Untitled",
        storage: Optional[StorageManager] = None,
        parent: Optional[QWidget] = None,
    ):
        super().__init__(parent)
        self.storage = storage or StorageManager()
        self.setWindowTitle("Save Program")
        self.resize(380, 140)

        layout = QVBoxLayout(self)

        row = QHBoxLayout()
        row.addWidget(QLabel("Program Name:"))
        self.name_edit = QLineEdit(existing_name if existing_name != "Untitled" else "")
        self.name_edit.setPlaceholderText("Enter unique program name...")
        row.addWidget(self.name_edit)
        layout.addLayout(row)

        self.lbl_warning = QLabel("")
        self.lbl_warning.setStyleSheet("color: #f6ad55; font-size: 11px;")
        layout.addWidget(self.lbl_warning)

        self.name_edit.textChanged.connect(self._check_duplicate)

        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self._validate_and_save)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _check_duplicate(self, text: str) -> None:
        name = text.strip()
        names = [p.name for p in self.storage.list_programs()]
        if name and name in names:
            self.lbl_warning.setText("⚠️ A program with this name already exists. Overwrite will occur.")
        else:
            self.lbl_warning.setText("")

    def _validate_and_save(self) -> None:
        name = self.name_edit.text().strip()
        if not name:
            QMessageBox.warning(self, "Invalid Name", "Program name cannot be empty.")
            return

        names = [p.name for p in self.storage.list_programs()]
        if name in names:
            confirm = QMessageBox.question(
                self,
                "Confirm Overwrite",
                f"Program '{name}' already exists. Are you sure you want to overwrite it?",
                QMessageBox.Yes | QMessageBox.No,
            )
            if confirm != QMessageBox.Yes:
                return

        self.accept()

    def get_name(self) -> str:
        return self.name_edit.text().strip()
