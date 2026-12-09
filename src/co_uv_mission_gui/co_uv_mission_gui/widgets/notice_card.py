"""A short-lived notice that takes the status slot in the left panel.

Kept out of a window-wide overlay on purpose: a marker is confirmed while the
operator is watching the map and the ArUco debug view on the right, and those
must stay visible.
"""
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import QFrame, QLabel, QVBoxLayout


class NoticeCard(QFrame):
    expired = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("noticeCard")
        self.setProperty("tone", "good")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(30, 22, 30, 22)
        layout.setSpacing(10)
        self.badge = QLabel(alignment=Qt.AlignCenter)
        self.badge.setObjectName("noticeBadge")
        self.text = QLabel(alignment=Qt.AlignCenter)
        self.text.setObjectName("noticeText")
        self.text.setWordWrap(True)
        layout.addStretch()
        layout.addWidget(self.badge)
        layout.addWidget(self.text)
        layout.addStretch()
        self.timer = QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.timeout.connect(self.expired.emit)

    def show_notice(self, badge, text, tone="good", seconds=4.0):
        self.badge.setText(badge)
        self.text.setText(text)
        self.setProperty("tone", tone)
        for widget in (self, self.badge, self.text):
            widget.style().unpolish(widget)
            widget.style().polish(widget)
        self.timer.start(int(seconds * 1000))

    def cancel(self):
        self.timer.stop()
