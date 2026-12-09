from Xlib import X, display
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QWindow
from PyQt5.QtWidgets import QLabel, QVBoxLayout, QWidget


class RvizEmbedder(QWidget):
    """Embed an RViz XWayland top-level window in a Qt5 container."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("rvizHost")
        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(0, 0, 0, 0)
        self.placeholder = QWidget()
        empty = QVBoxLayout(self.placeholder)
        empty.setSpacing(10)
        empty.addStretch()
        glyph = QLabel("◎", alignment=Qt.AlignCenter)
        glyph.setObjectName("rvizGlyph")
        glyph.setFixedSize(64, 64)
        self.title = QLabel("실시간 SLAM 뷰", alignment=Qt.AlignCenter)
        self.title.setObjectName("rvizPlaceholder")
        self.hint = QLabel("임무를 시작하면 RViz 창이 열립니다",
                           alignment=Qt.AlignCenter)
        self.hint.setObjectName("rvizHint")
        empty.addWidget(glyph, 0, Qt.AlignHCenter)
        empty.addWidget(self.title)
        empty.addWidget(self.hint)
        empty.addStretch()
        self.layout.addWidget(self.placeholder)
        self.container = None
        self.foreign_window = None
        self.target_pid = 0
        self.attempts = 0
        self.timer = QTimer(self)
        self.timer.setInterval(150)
        self.timer.timeout.connect(self._try_attach)

    def attach_process(self, pid):
        self.detach()
        self.target_pid = int(pid)
        self.attempts = 0
        self.title.setText("RViz 시작 중")
        self.hint.setText("창을 불러오는 중입니다")
        self.timer.start()

    def _try_attach(self):
        self.attempts += 1
        window_id = self._window_for_pid(self.target_pid)
        if window_id:
            self.timer.stop()
            self.foreign_window = QWindow.fromWinId(window_id)
            self.container = QWidget.createWindowContainer(
                self.foreign_window, self)
            self.layout.replaceWidget(self.placeholder, self.container)
            self.placeholder.hide()
            self.container.show()
        elif self.attempts >= 100:
            self.timer.stop()
            self.title.setText("RViz 창을 임베딩할 수 없습니다")
            self.hint.setText("RViz는 별도 창으로 실행됩니다")

    @staticmethod
    def _window_for_pid(pid):
        try:
            connection = display.Display()
            atom = connection.intern_atom("_NET_WM_PID")
            candidates = []

            def visit(window):
                try:
                    prop = window.get_full_property(atom, X.AnyPropertyType)
                    if prop and prop.value and int(prop.value[0]) == pid:
                        attributes = window.get_attributes()
                        geometry = window.get_geometry()
                        if attributes.map_state == X.IsViewable:
                            candidates.append(
                                (int(geometry.width) * int(geometry.height), window.id)
                            )
                    for child in window.query_tree().children:
                        visit(child)
                except Exception:
                    return

            visit(connection.screen().root)
            connection.close()
            return max(candidates)[1] if candidates else None
        except Exception:
            return None

    def detach(self):
        self.timer.stop()
        if self.container is not None:
            self.layout.removeWidget(self.container)
            self.container.setParent(None)
            self.container.deleteLater()
            self.container = None
            self.foreign_window = None
        self.placeholder.show()
        if self.layout.indexOf(self.placeholder) < 0:
            self.layout.addWidget(self.placeholder)
        self.title.setText("실시간 SLAM 뷰")
        self.hint.setText("임무를 시작하면 RViz 창이 열립니다")
