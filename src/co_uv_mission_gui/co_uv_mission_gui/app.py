import sys

from PyQt5.QtWidgets import QApplication

from .main_window import MissionWindow
from .managers.rviz_layout import screen_split


def main():
    app = QApplication(sys.argv)
    window = MissionWindow()
    screen = app.primaryScreen()
    if screen is not None:
        # Right share of the screen, leaving the left for the SLAM RViz window
        # this GUI launches. Not maximised: that would cover it again.
        _rviz, dashboard = screen_split(
            screen.availableGeometry(), window.minimumSizeHint().width())
        window.setGeometry(*dashboard)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
