"""Shared dark UI palette and scroll-area helpers for Collarms.

Eliminates Qt's default light/white QPalette fallbacks and QScrollArea
bit-blit framing artifacts around rounded buttons and sliders during scrolling.
"""

from __future__ import annotations

from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QFrame, QScrollArea, QWidget

DARK_BG = "#1a1c23"
DARK_CARD_BG = "#151822"
DARK_PANEL_BG = "#1e212b"
DARK_BUTTON_BG = "#2d3748"
DARK_TEXT = "#e2e8f0"
DARK_DISABLED_TEXT = "#4a5568"
ACCENT_BLUE = "#3182ce"


def build_dark_palette() -> QPalette:
    """Build a dark QPalette matching style.qss so Qt never falls back to white."""
    palette = QPalette()
    bg = QColor(DARK_BG)
    card_bg = QColor(DARK_CARD_BG)
    panel_bg = QColor(DARK_PANEL_BG)
    btn_bg = QColor(DARK_BUTTON_BG)
    text = QColor(DARK_TEXT)
    disabled_text = QColor(DARK_DISABLED_TEXT)
    accent = QColor(ACCENT_BLUE)

    palette.setColor(QPalette.ColorRole.Window, bg)
    palette.setColor(QPalette.ColorRole.WindowText, text)
    palette.setColor(QPalette.ColorRole.Base, card_bg)
    palette.setColor(QPalette.ColorRole.AlternateBase, panel_bg)
    palette.setColor(QPalette.ColorRole.ToolTipBase, panel_bg)
    palette.setColor(QPalette.ColorRole.ToolTipText, text)
    palette.setColor(QPalette.ColorRole.Text, text)
    palette.setColor(QPalette.ColorRole.Button, btn_bg)
    palette.setColor(QPalette.ColorRole.ButtonText, text)
    palette.setColor(QPalette.ColorRole.BrightText, QColor("#ffffff"))
    palette.setColor(QPalette.ColorRole.Light, QColor("#3d4a66"))
    palette.setColor(QPalette.ColorRole.Midlight, btn_bg)
    palette.setColor(QPalette.ColorRole.Mid, QColor("#232a3b"))
    palette.setColor(QPalette.ColorRole.Dark, QColor("#121318"))
    palette.setColor(QPalette.ColorRole.Shadow, QColor("#090d16"))
    palette.setColor(QPalette.ColorRole.Highlight, accent)
    palette.setColor(QPalette.ColorRole.HighlightedText, QColor("#ffffff"))

    palette.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.WindowText, disabled_text)
    palette.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.Text, disabled_text)
    palette.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.ButtonText, disabled_text)
    return palette


def apply_dark_palette(target: object) -> None:
    """Apply the dark palette to a QApplication or QWidget."""
    if target is not None and hasattr(target, "setPalette"):
        target.setPalette(build_dark_palette())


def configure_scroll_area(scroll: QScrollArea, repaint_on_scroll: bool = True) -> None:
    """Configure a QScrollArea with opaque dark background and clean scroll repaints."""
    scroll.setFrameShape(QFrame.Shape.NoFrame)
    scroll.setStyleSheet(f"QScrollArea {{ border: none; background-color: {DARK_BG}; }}")
    apply_dark_palette(scroll)

    vp: QWidget = scroll.viewport()
    if vp is not None:
        apply_dark_palette(vp)
        vp.setAutoFillBackground(True)
        vp.setStyleSheet(f"background-color: {DARK_BG};")
        if repaint_on_scroll:
            scroll.verticalScrollBar().valueChanged.connect(lambda _v, v=vp: v.update())
            scroll.horizontalScrollBar().valueChanged.connect(lambda _v, v=vp: v.update())
