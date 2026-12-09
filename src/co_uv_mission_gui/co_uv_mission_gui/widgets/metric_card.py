"""Sensor rate as a stat tile: headline number plus a live sparkline.

One series per card, named by the card's own title, so the trace carries no
identity of its own - it is coloured by state (receiving / stale) and the state
is always spelled out in text beside it, never by colour alone.
"""
from collections import deque

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import (
    QColor, QLinearGradient, QPainter, QPainterPath, QPen,
)
from PyQt5.QtWidgets import (
    QFrame, QHBoxLayout, QLabel, QSizePolicy, QVBoxLayout, QWidget,
)

ACCENT = "#3182F6"
IDLE_TRACE = "#D4DAE0"
SURFACE = "#FFFFFF"
CAPACITY = 60


class MetricCard(QFrame):
    def __init__(self, title, unit, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        self.unit = unit
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 14, 24, 12)
        layout.setSpacing(2)

        head = QHBoxLayout()
        head.setSpacing(8)
        name = QLabel(title)
        name.setObjectName("metricName")
        self.dot = QLabel("●")
        self.dot.setObjectName("metricDot")
        self.dot.setProperty("tone", "off")
        head.addWidget(name)
        head.addStretch()
        head.addWidget(self.dot)
        layout.addLayout(head)

        reading = QHBoxLayout()
        reading.setSpacing(4)
        self.value = QLabel("0.0" if unit else "대기")
        self.value.setObjectName("metricValue")
        reading.addWidget(self.value)
        if unit:
            suffix = QLabel(unit)
            suffix.setObjectName("metricUnit")
            reading.addWidget(suffix, 0, Qt.AlignBottom)
        reading.addStretch()
        layout.addLayout(reading)

        self.state = QLabel("연결 끊김" if unit else "대기 중")
        self.state.setObjectName("metricState")
        self.state.setProperty("tone", "off")
        layout.addWidget(self.state)
        self.spark = _Sparkline()
        layout.addWidget(self.spark, 1)

    def set_reading(self, value, state, tone, sample=None):
        self.value.setText(value)
        self.state.setText(state)
        for widget in (self.state, self.dot):
            widget.setProperty("tone", tone)
            widget.style().unpolish(widget)
            widget.style().polish(widget)
        if sample is not None:
            self.spark.push(sample, tone == "live")
            self.setToolTip(self.spark.summary(self.unit))


class _Sparkline(QWidget):
    """Baseline-anchored area trace of the recent readings. No axes: the
    headline number carries the value, the trace only carries the shape."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.samples = deque(maxlen=CAPACITY)
        self.live = False
        self.setMinimumHeight(18)

    def push(self, value, live):
        self.samples.append(float(value))
        self.live = live
        self.update()

    def summary(self, unit):
        if not self.samples:
            return ""
        return (f"현재 {self.samples[-1]:.1f}{unit} · "
                f"최소 {min(self.samples):.1f} · 최대 {max(self.samples):.1f} "
                f"(최근 {len(self.samples)}회)")

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        width, height = self.width(), self.height()
        colour = QColor(ACCENT if self.live else IDLE_TRACE)
        if len(self.samples) < 2 or max(self.samples) <= 0:
            painter.setPen(QPen(QColor(IDLE_TRACE), 2, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(0, height - 3, width, height - 3)
            painter.end()
            return

        peak = max(self.samples) * 1.18
        step = width / (CAPACITY - 1)
        offset = width - step * (len(self.samples) - 1)
        points = [
            QPointF(offset + step * index,
                    height - 3 - (value / peak) * (height - 8))
            for index, value in enumerate(self.samples)
        ]

        area = QPainterPath(QPointF(points[0].x(), height))
        for point in points:
            area.lineTo(point)
        area.lineTo(points[-1].x(), height)
        area.closeSubpath()
        gradient = QLinearGradient(0, 0, 0, height)
        top = QColor(colour)
        top.setAlpha(64)
        bottom = QColor(colour)
        bottom.setAlpha(0)
        gradient.setColorAt(0.0, top)
        gradient.setColorAt(1.0, bottom)
        painter.fillPath(area, gradient)

        trace = QPainterPath(points[0])
        for point in points[1:]:
            trace.lineTo(point)
        painter.setPen(QPen(colour, 2, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.drawPath(trace)

        # The latest reading gets a marker, ringed in the surface colour so it
        # stays separable where the trace doubles back under it.
        last = points[-1]
        painter.setPen(QPen(QColor(SURFACE), 2))
        painter.setBrush(colour)
        painter.drawEllipse(QRectF(last.x() - 4, last.y() - 4, 8, 8))
        painter.end()
