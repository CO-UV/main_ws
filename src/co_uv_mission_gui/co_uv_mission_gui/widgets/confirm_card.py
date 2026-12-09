"""In-panel confirmation with a countdown.

Deliberately not a modal dialog: the operator has to keep reading the map and
the debug view on the right while deciding, and a modal blocks every click in
the window it belongs to.
"""
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import QFrame, QLabel, QPushButton, QVBoxLayout


class ConfirmCard(QFrame):
    confirmed = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("confirmCard")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(30, 18, 30, 18)
        layout.setSpacing(8)
        self.title = QLabel(alignment=Qt.AlignCenter)
        self.title.setObjectName("confirmTitle")
        self.body = QLabel(alignment=Qt.AlignCenter)
        self.body.setObjectName("confirmBody")
        self.body.setWordWrap(True)
        self.counter = QLabel("00:30", alignment=Qt.AlignCenter)
        self.counter.setObjectName("countdown")
        self.action = QPushButton()
        self.action.setObjectName("primary")
        self.action.setCursor(Qt.PointingHandCursor)
        self.action.clicked.connect(self._finish)
        layout.addWidget(self.title)
        layout.addWidget(self.body)
        layout.addStretch()
        layout.addWidget(self.counter)
        layout.addWidget(self.action)
        self.remaining = 0
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)

    def ask(self, title, body, button, seconds=30):
        self.title.setText(title)
        self.body.setText(body)
        self.action.setText(button)
        self.remaining = seconds
        self.counter.setText(f"00:{seconds:02d}")
        self.timer.start(1000)

    def cancel(self):
        self.timer.stop()

    def _tick(self):
        self.remaining -= 1
        self.counter.setText(f"00:{max(self.remaining, 0):02d}")
        if self.remaining <= 0:
            self._finish()

    def _finish(self):
        if not self.timer.isActive():
            return
        self.timer.stop()
        self.confirmed.emit()
