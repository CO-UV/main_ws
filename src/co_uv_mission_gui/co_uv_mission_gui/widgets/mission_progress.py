"""Mission progress as a painted timeline rather than a list of glyph rows."""
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QFrame, QHBoxLayout, QLabel, QSizePolicy, QVBoxLayout, QWidget,
)

RAIL_X = 12
RADIUS = 11
LABEL_X = 46
ROW_HEIGHT = 56

BLUE = "#3182F6"
BLUE_RAIL = "#B9D8FF"
RED = "#F04452"
RAIL = "#E5E8EB"
INK = "#191F28"
INK_DONE = "#4E5968"
INK_TODO = "#8B95A1"
NOTE = "#8B95A1"

STATE_STYLE = {
    # ring, fill, label colour, label weight
    "done": (BLUE, BLUE, INK_DONE, QFont.DemiBold),
    "current": (BLUE, "#FFFFFF", INK, QFont.Black),
    "error": (RED, RED, "#E02D3C", QFont.Black),
    "todo": (RAIL, "#FFFFFF", INK_TODO, QFont.DemiBold),
}


class MissionProgress(QFrame):
    """Card holding the step rail, its labels and a completed-step counter."""

    def __init__(self, steps, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(30, 20, 30, 18)
        layout.setSpacing(14)
        header = QHBoxLayout()
        title = QLabel("미션 진행")
        title.setObjectName("cardTitle")
        self.counter = QLabel(f"0 / {len(steps)}")
        self.counter.setObjectName("stepCounter")
        header.addWidget(title)
        header.addStretch()
        header.addWidget(self.counter)
        layout.addLayout(header)
        self.timeline = _Timeline(steps)
        layout.addWidget(self.timeline, 1)

    def set_states(self, states, notes):
        self.timeline.states = list(states)
        self.timeline.notes = list(notes)
        done = sum(1 for state in states if state == "done")
        self.counter.setText(f"{done} / {len(states)}")
        self.timeline.update()


class _Timeline(QWidget):
    def __init__(self, steps, parent=None):
        super().__init__(parent)
        self.steps = list(steps)
        self.states = ["todo"] * len(self.steps)
        self.notes = ["대기"] * len(self.steps)
        self.setMinimumHeight(len(self.steps) * ROW_HEIGHT)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setRenderHint(QPainter.TextAntialiasing)
        rows = len(self.steps)
        pitch = self.height() / rows
        centers = [pitch * (index + 0.5) for index in range(rows)]
        self._draw_rail(painter, centers)
        for index, label in enumerate(self.steps):
            state = self.states[index]
            self._draw_marker(painter, centers[index], state)
            self._draw_text(painter, centers[index], label, self.notes[index], state)
        painter.end()

    def _draw_rail(self, painter, centers):
        """The connector reads as filled up to the step the run has reached."""
        for index in range(len(centers) - 1):
            reached = self.states[index] == "done"
            painter.setPen(QPen(QColor(BLUE_RAIL if reached else RAIL), 2,
                                Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(RAIL_X, int(centers[index] + RADIUS + 3),
                             RAIL_X, int(centers[index + 1] - RADIUS - 3))

    def _draw_marker(self, painter, y, state):
        ring, fill, _ink, _weight = STATE_STYLE[state]
        painter.setPen(QPen(QColor(ring), 2))
        painter.setBrush(QColor(fill))
        painter.drawEllipse(QRectF(RAIL_X - RADIUS, y - RADIUS, RADIUS * 2, RADIUS * 2))
        if state == "done":
            painter.setPen(QPen(QColor("#FFFFFF"), 2, Qt.SolidLine, Qt.RoundCap,
                                Qt.RoundJoin))
            painter.drawPolyline(QPolygonF([
                QPointF(RAIL_X - 3.4, y + 0.2),
                QPointF(RAIL_X - 1.0, y + 2.8),
                QPointF(RAIL_X + 3.6, y - 2.8),
            ]))
        elif state == "current":
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(BLUE))
            painter.drawEllipse(QRectF(RAIL_X - 3.5, y - 3.5, 7, 7))
        elif state == "error":
            painter.setPen(QPen(QColor("#FFFFFF"), 2, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(RAIL_X, int(y - 4), RAIL_X, int(y + 1))
            painter.drawPoint(RAIL_X, int(y + 4))

    def _draw_text(self, painter, y, label, note, state):
        _ring, _fill, ink, weight = STATE_STYLE[state]
        title_font = QFont(self.font())
        title_font.setPixelSize(30)
        title_font.setWeight(weight)
        painter.setFont(title_font)
        painter.setPen(QColor(ink))
        metrics = painter.fontMetrics()
        baseline = int(y + metrics.capHeight() / 2)
        painter.drawText(LABEL_X, baseline, label)
        note_font = QFont(self.font())
        note_font.setPixelSize(25)
        note_font.setWeight(QFont.DemiBold)
        painter.setFont(note_font)
        painter.setPen(QColor("#1B64DA" if state == "current" else
                              "#E02D3C" if state == "error" else NOTE))
        painter.drawText(QRectF(LABEL_X, y - 10, self.width() - LABEL_X, 20),
                         Qt.AlignRight | Qt.AlignVCenter, note)
