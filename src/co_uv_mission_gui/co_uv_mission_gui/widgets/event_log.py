"""Recent mission events, newest first, instead of a single scrolling line."""
from collections import deque

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QFrame, QHBoxLayout, QLabel, QSizePolicy, QVBoxLayout,
)

DEPTH = 3


class EventLog(QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.entries = deque(maxlen=DEPTH)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(30, 16, 30, 14)
        layout.setSpacing(8)
        title = QLabel("최근 이벤트")
        title.setObjectName("cardTitle")
        layout.addWidget(title)
        self.rows = []
        for index in range(DEPTH):
            row = QHBoxLayout()
            row.setSpacing(14)
            stamp = QLabel()
            stamp.setObjectName("eventTime")
            stamp.setFixedWidth(100)
            text = QLabel()
            text.setObjectName("eventText")
            text.setProperty("tone", "latest" if index == 0 else "past")
            text.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            row.addWidget(stamp, 0, Qt.AlignTop)
            row.addWidget(text, 1)
            layout.addLayout(row)
            self.rows.append((stamp, text))
        layout.addStretch()
        self._render()

    def append(self, stamp, text):
        self.entries.appendleft((stamp, text))
        self._render()

    def _render(self):
        for index, (stamp_label, text_label) in enumerate(self.rows):
            if index < len(self.entries):
                stamp, text = self.entries[index]
            else:
                stamp, text = "", "—" if index == 0 else ""
            stamp_label.setText(stamp)
            text_label.setText(text)
            text_label.setToolTip(text)
