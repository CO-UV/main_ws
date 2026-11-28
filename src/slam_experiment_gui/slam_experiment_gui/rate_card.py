"""One pipeline stage as a stat tile: headline Hz plus a live sparkline.

One series per card, named by the card's own title, so the trace needs no
identity of its own: it is coloured by state and the state is always spelled
out in words beside it, never by colour alone.

The trace has no axes. The headline number carries the value; the trace only
carries the shape, which is what tells a steady 15 Hz apart from one that is
sawtoothing between 30 and 2 at the same average.
"""

from collections import deque

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QLinearGradient, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from .theme import ACCENT, IDLE_TRACE, RED, SURFACE, repolish

#: Readings kept per card. At the 500 ms refresh the window holds ~25 s,
#: which covers a VO dropout and its recovery in one glance.
CAPACITY = 50

#: Trace height. Tall enough that a dip reads as a dip rather than as a
#: thicker line, which is the whole reason the trace is here.
SPARK_HEIGHT = 48


class RateCard(QFrame):
    """Arrival rate for one topic, with its diagnosis in the tooltip."""

    def __init__(self, stage, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("rateCard")
        self.setProperty("tone", "off")
        self.stage = stage
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        self.setMinimumWidth(336)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(32, 24, 32, 20)
        layout.setSpacing(5)

        head = QHBoxLayout()
        head.setSpacing(14)
        name = QLabel(stage.title)
        name.setObjectName("rateName")
        self.dot = QLabel("●")
        self.dot.setObjectName("rateDot")
        self.dot.setProperty("tone", "off")
        head.addWidget(name)
        head.addStretch()
        head.addWidget(self.dot)
        layout.addLayout(head)

        reading = QHBoxLayout()
        reading.setSpacing(8)
        self.value = QLabel("—")
        self.value.setObjectName("rateValue")
        self.value.setProperty("tone", "off")
        unit = QLabel("Hz")
        unit.setObjectName("rateUnit")
        reading.addWidget(self.value)
        reading.addWidget(unit, 0, Qt.AlignBottom)
        reading.addStretch()
        layout.addLayout(reading)

        self.state = QLabel("대기")
        self.state.setObjectName("rateState")
        self.state.setProperty("tone", "off")
        layout.addWidget(self.state)

        self.spark = _Sparkline()
        layout.addWidget(self.spark)
        self._apply_tooltip()

    def set_reading(self, value: str, state: str, tone: str, sample=None) -> None:
        self.value.setText(value)
        self.state.setText(state)
        for widget in (self.value, self.state, self.dot, self):
            widget.setProperty("tone", tone)
            repolish(widget)
        if sample is not None:
            self.spark.push(sample, tone)
        self._apply_tooltip()

    def reset(self) -> None:
        self.spark.clear()
        self.set_reading("—", "대기", "off")

    def _apply_tooltip(self) -> None:
        self.setToolTip(
            f"{self.stage.topic}\n{self.stage.message}\n\n"
            f"{self.stage.hint}{self.spark.summary()}"
        )


class _Sparkline(QWidget):
    """Baseline-anchored area trace of the recent readings."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.samples: deque = deque(maxlen=CAPACITY)
        self.tone = "off"
        self.setFixedHeight(SPARK_HEIGHT)

    def push(self, value: float, tone: str) -> None:
        self.samples.append(float(value))
        self.tone = tone
        self.update()

    def clear(self) -> None:
        self.samples.clear()
        self.tone = "off"
        self.update()

    def summary(self) -> str:
        if len(self.samples) < 2:
            return ""
        return (
            f"\n\n최근 {len(self.samples)}회: "
            f"최소 {min(self.samples):.1f} · 최대 {max(self.samples):.1f} Hz"
        )

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        width, height = self.width(), self.height()
        colour = QColor(
            {"live": ACCENT, "error": RED}.get(self.tone, IDLE_TRACE)
        )
        # Nothing to shape yet, or a flat zero: draw the baseline so the card
        # still has a floor and does not look like a rendering failure.
        if len(self.samples) < 2 or max(self.samples) <= 0:
            painter.setPen(
                QPen(QColor(IDLE_TRACE), 4, Qt.SolidLine, Qt.RoundCap)
            )
            painter.drawLine(0, height - 6, width, height - 6)
            painter.end()
            return

        peak = max(self.samples) * 1.18
        step = width / (CAPACITY - 1)
        offset = width - step * (len(self.samples) - 1)
        points = [
            QPointF(
                offset + step * index,
                height - 6 - (value / peak) * (height - 17),
            )
            for index, value in enumerate(self.samples)
        ]

        area = QPainterPath(QPointF(points[0].x(), height))
        for point in points:
            area.lineTo(point)
        area.lineTo(points[-1].x(), height)
        area.closeSubpath()
        gradient = QLinearGradient(0, 0, 0, height)
        top = QColor(colour)
        top.setAlpha(60)
        bottom = QColor(colour)
        bottom.setAlpha(0)
        gradient.setColorAt(0.0, top)
        gradient.setColorAt(1.0, bottom)
        painter.fillPath(area, gradient)

        trace = QPainterPath(points[0])
        for point in points[1:]:
            trace.lineTo(point)
        painter.setPen(
            QPen(colour, 3.0, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        )
        painter.drawPath(trace)

        # The latest reading gets a marker, ringed in the surface colour so it
        # stays separable where the trace doubles back under it.
        last = points[-1]
        painter.setPen(QPen(QColor(SURFACE), 3))
        painter.setBrush(colour)
        painter.drawEllipse(QRectF(last.x() - 6, last.y() - 6, 12, 12))
        painter.end()
