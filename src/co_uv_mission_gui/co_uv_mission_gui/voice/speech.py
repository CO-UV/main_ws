"""Mission narration: a piper worker process the window writes phrases to.

Voice is an accessory to the mission, never a dependency of it. Every failure
here - no piper install, no voice model, no sound device - is reported once and
then stays silent; nothing in the run is allowed to stop because of it.
"""
import os
from pathlib import Path

from PyQt5.QtCore import QObject, QProcess, pyqtSignal

# Everything piper needs, kept out of site-packages on purpose: it depends on
# numpy 2, and the ROS and VTK extension modules loaded in this process are
# built against numpy 1. `scripts/install_voice.sh` populates this.
DEFAULT_HOME = Path.home() / ".local" / "share" / "co-uv-voice"


def voice_home():
    return Path(os.environ.get("CO_UV_VOICE_HOME", DEFAULT_HOME))


def find_model(home):
    """The configured voice, else the only one installed."""
    configured = os.environ.get("CO_UV_VOICE_MODEL")
    if configured:
        path = Path(configured)
        return path if path.is_file() else None
    models = sorted((home / "voices").glob("*.onnx"))
    return models[0] if models else None


def piper_environment(home, base=None):
    """Child environment with the private piper install first on the path.

    Prepended rather than appended: the numpy that comes with piper has to win
    inside the worker, and only inside it.
    """
    environment = dict(os.environ if base is None else base)
    library = home / "lib"
    if library.is_dir():
        existing = environment.get("PYTHONPATH", "")
        environment["PYTHONPATH"] = (
            f"{library}{os.pathsep}{existing}" if existing else str(library))
    return environment


class MissionVoice(QObject):
    """Speaks queued phrases; a no-op when the voice could not be started."""

    unavailable = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = None
        self._last = None

    def start(self):
        home = voice_home()
        model = find_model(home)
        if model is None:
            self.unavailable.emit(f"음성 모델을 찾을 수 없습니다 ({home / 'voices'})")
            return False
        worker = Path(__file__).with_name("worker.py")
        process = QProcess(self)
        process.setProcessEnvironment(self._qt_environment(home))
        # Worker diagnostics go to the terminal, not the event log: that panel
        # holds three lines of mission history and voice is not mission news.
        process.setProcessChannelMode(QProcess.ForwardedErrorChannel)
        process.finished.connect(self._worker_finished)
        process.start("python3", [str(worker), "--model", str(model)])
        if not process.waitForStarted(5000):
            self.unavailable.emit("음성 합성 프로세스를 시작할 수 없습니다")
            return False
        self.process = process
        return True

    @staticmethod
    def _qt_environment(home):
        from PyQt5.QtCore import QProcessEnvironment

        environment = QProcessEnvironment()
        for key, value in piper_environment(home).items():
            environment.insert(key, value)
        return environment

    def say(self, text):
        """Queue one phrase. Repeats of the current line are dropped: a state
        can be re-announced by two paths, and hearing it twice sounds broken."""
        if not text or self.process is None:
            return
        if self.process.state() == QProcess.NotRunning:
            return
        if text == self._last:
            return
        self._last = text
        self.process.write((text.replace("\n", " ") + "\n").encode("utf-8"))

    def _worker_finished(self, code, _status):
        self.process = None
        if code != 0:
            self.unavailable.emit(f"음성 합성이 종료되었습니다 ({code})")

    def shutdown(self):
        """Closing stdin is the documented exit; kill only if it ignores it."""
        process, self.process = self.process, None
        if process is None or process.state() == QProcess.NotRunning:
            return
        # A planned exit is not an outage; unhook the reporter before asking.
        process.finished.disconnect(self._worker_finished)
        process.closeWriteChannel()
        if not process.waitForFinished(2000):
            process.kill()
            process.waitForFinished(500)
