"""Shared look for the experiment window.

The palette is the one co_uv_mission_gui uses, so the two GUIs read as one
system. The type scale is not: the mission window is driven from across a
room at 26 px base. This one sits higher still, at 32: it is read on a
2880x1800 panel from a normal desk distance, and at the 13 px a desktop tool
would usually take, Korean glyphs on this display are squinted at rather than
read. Weight and colour carry the rest of the hierarchy.

Severity colours are the same four the event tree already painted with, kept
here so the stylesheet and the tree cannot drift apart.
"""

from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import QGraphicsDropShadowEffect

#: Toss-like neutrals plus one accent, shared with co_uv_mission_gui.
BACKGROUND = "#F2F4F6"
SURFACE = "#FFFFFF"
BORDER = "#E5E8EB"
TEXT = "#191F28"
TEXT_MUTED = "#8B95A1"
TEXT_SUBTLE = "#B0B8C1"
TEXT_BODY = "#4E5968"
ACCENT = "#3182F6"
ACCENT_DARK = "#1B64DA"
ACCENT_WASH = "#E8F3FF"
GREEN = "#048848"
AMBER = "#C77700"
RED = "#E02D3C"
IDLE_TRACE = "#D4DAE0"

#: Event-tree severities. Darker than the originals because they now sit on
#: white rather than on the default window grey, where the light tones failed
#: contrast.
SEVERITY_COLOURS = {
    "info": QColor(ACCENT),
    "success": QColor(GREEN),
    "warning": QColor(AMBER),
    "critical": QColor(RED),
}

STYLESHEET = f"""
QWidget {{
    color: {TEXT};
    font-family: "Pretendard", "Noto Sans CJK KR", "Noto Sans KR", sans-serif;
    font-size: 32px;
}}
QMainWindow, #page {{ background: {BACKGROUND}; }}
QLabel {{ background: transparent; }}
QToolTip {{
    background: {TEXT};
    color: {SURFACE};
    border: 0;
    padding: 14px 18px;
    font-size: 26px;
}}

/* A group box is the card. The title is lifted out of the frame and set as
   an eyebrow, so the panels read as stacked cards rather than as nested
   boxes. */
QGroupBox {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-radius: 24px;
    margin-top: 32px;
    padding: 22px 30px 20px 30px;
    font-size: 26px;
    font-weight: 800;
    color: {TEXT_MUTED};
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 8px;
    top: 2px;
    padding: 0;
    letter-spacing: 1px;
}}

#fieldLabel {{ color: {TEXT_MUTED}; font-size: 26px; font-weight: 700; }}
#pathLabel {{
    color: {TEXT_BODY};
    font-family: "JetBrains Mono", "D2Coding", monospace;
    font-size: 26px;
}}
#panelTitle {{ color: {TEXT}; font-size: 30px; font-weight: 800; }}
#warning {{ color: {RED}; font-size: 26px; font-weight: 700; }}

QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-radius: 14px;
    padding: 14px 16px;
    selection-background-color: {ACCENT_WASH};
    selection-color: {TEXT};
}}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{
    border: 1px solid {ACCENT};
}}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled,
QComboBox:disabled {{
    background: {BACKGROUND};
    color: {TEXT_SUBTLE};
}}
QSpinBox::up-button, QSpinBox::down-button,
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{ width: 28px; }}
QComboBox::drop-down {{ border: 0; width: 34px; }}

QPushButton {{
    background: {BACKGROUND};
    color: {TEXT_BODY};
    border: 0;
    border-radius: 16px;
    padding: 15px 30px;
    font-size: 26px;
    font-weight: 700;
}}
QPushButton:hover {{ background: {ACCENT_WASH}; color: {ACCENT_DARK}; }}
QPushButton:pressed {{ background: #D6E9FF; }}
QPushButton:disabled {{ background: {BACKGROUND}; color: {TEXT_SUBTLE}; }}

#primary {{ background: {ACCENT}; color: {SURFACE}; padding: 15px 38px; }}
#primary:hover {{ background: {ACCENT_DARK}; color: {SURFACE}; }}
#primary:pressed {{ background: #1957C2; }}
#primary:disabled {{ background: #C9D5E5; color: {SURFACE}; }}

#danger {{ background: #FEECEE; color: {RED}; }}
#danger:hover {{ background: #FDD8DC; color: {RED}; }}
#danger:disabled {{ background: {BACKGROUND}; color: {TEXT_SUBTLE}; }}

QCheckBox {{ spacing: 14px; color: {TEXT_BODY}; font-size: 26px; font-weight: 600; }}
QCheckBox:disabled {{ color: {TEXT_SUBTLE}; }}
QCheckBox::indicator {{
    width: 30px; height: 30px;
    border: 3px solid #C9CFD6;
    border-radius: 8px;
    background: {SURFACE};
}}
QCheckBox::indicator:checked {{
    background: {ACCENT};
    border: 3px solid {ACCENT};
    image: none;
}}
QCheckBox::indicator:disabled {{ background: {BACKGROUND}; border: 3px solid {BORDER}; }}

/* Run state, shown as a pill so it is legible without relying on the dot's
   colour alone. */
#pill {{
    background: {BACKGROUND};
    color: {TEXT_MUTED};
    border-radius: 18px;
    padding: 9px 22px;
    font-size: 26px;
    font-weight: 800;
}}
#pill[tone="live"] {{ background: {ACCENT_WASH}; color: {ACCENT_DARK}; }}
#pill[tone="error"] {{ background: #FEECEE; color: {RED}; }}

#statChip {{
    color: {TEXT_BODY};
    font-size: 26px;
    font-weight: 700;
}}
#statChipMuted {{ color: {TEXT_SUBTLE}; font-size: 26px; font-weight: 700; }}

/* Rate cards. */
#rateCard {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-radius: 24px;
}}
#rateCard[tone="error"] {{ border: 2px solid #F5C2C7; }}
#rateName {{ color: {TEXT_MUTED}; font-size: 24px; font-weight: 800; letter-spacing: 1px; }}
#rateValue {{ color: {TEXT}; font-size: 62px; font-weight: 800; }}
#rateValue[tone="off"] {{ color: {TEXT_SUBTLE}; }}
#rateValue[tone="error"] {{ color: {RED}; }}
#rateUnit {{ color: {TEXT_MUTED}; font-size: 27px; font-weight: 700; }}
#rateState {{ color: {TEXT_MUTED}; font-size: 24px; font-weight: 700; }}
#rateState[tone="live"] {{ color: {GREEN}; }}
#rateState[tone="error"] {{ color: {RED}; }}
#rateDot {{ color: {IDLE_TRACE}; font-size: 24px; }}
#rateDot[tone="live"] {{ color: {GREEN}; }}
#rateDot[tone="error"] {{ color: {RED}; }}

QTextEdit, QTreeWidget {{
    background: {SURFACE};
    border: 1px solid {BORDER};
    border-radius: 20px;
    padding: 10px;
}}
QTreeWidget {{ alternate-background-color: #FAFBFC; outline: 0; }}
QTreeWidget::item {{ padding: 9px 5px; }}
QTreeWidget::item:selected {{ background: {ACCENT_WASH}; color: {TEXT}; }}
QHeaderView::section {{
    background: {SURFACE};
    color: {TEXT_MUTED};
    border: 0;
    border-bottom: 1px solid {BORDER};
    padding: 13px 13px;
    font-size: 24px;
    font-weight: 800;
}}

QSplitter::handle {{ background: transparent; width: 20px; }}
QScrollBar:vertical {{ background: transparent; width: 18px; margin: 4px 0; }}
QScrollBar::handle:vertical {{
    background: {IDLE_TRACE}; border-radius: 9px; min-height: 60px;
}}
QScrollBar::handle:vertical:hover {{ background: {TEXT_SUBTLE}; }}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{ background: none; }}
QScrollBar:horizontal {{ background: transparent; height: 18px; margin: 0 4px; }}
QScrollBar::handle:horizontal {{
    background: {IDLE_TRACE}; border-radius: 9px; min-width: 60px;
}}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {{ width: 0; }}
QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal {{ background: none; }}

QStatusBar {{ background: {BACKGROUND}; color: {TEXT_MUTED}; font-size: 26px; }}
QStatusBar::item {{ border: 0; }}
"""


def card_shadow(widget, blur: int = 36, alpha: int = 20, offset: int = 4):
    """QSS has no box-shadow, so the card lift is a graphics effect."""
    effect = QGraphicsDropShadowEffect(widget)
    effect.setBlurRadius(blur)
    effect.setOffset(0, offset)
    effect.setColor(QColor(25, 31, 40, alpha))
    widget.setGraphicsEffect(effect)
    return widget


def repolish(widget) -> None:
    """Re-evaluate the stylesheet after a dynamic property changed."""
    widget.style().unpolish(widget)
    widget.style().polish(widget)
