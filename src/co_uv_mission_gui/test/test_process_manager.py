import os
import signal
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtCore import QProcess
from PyQt5.QtWidgets import QApplication

from co_uv_mission_gui.managers.process_manager import ProcessManager

# Stands in for a ros2 launch tree that will not take a hint: the parent and
# the node it spawned both ignore SIGINT and SIGTERM.
STUBBORN = """
import os, signal, subprocess, sys, time
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
child = subprocess.Popen([sys.executable, "-c",
    "import signal, time;"
    "signal.signal(signal.SIGINT, signal.SIG_IGN);"
    "signal.signal(signal.SIGTERM, signal.SIG_IGN);"
    "time.sleep(120)"])
sys.stdout.write(f"{os.getpid()} {child.pid}\\n")
sys.stdout.flush()
time.sleep(120)
"""


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def _alive(pid):
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def _wait_gone(pids, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline and any(_alive(pid) for pid in pids):
        time.sleep(0.05)
    return [pid for pid in pids if _alive(pid)]


def test_shutdown_reaps_the_whole_process_group(app, tmp_path):
    script = tmp_path / "stubborn.py"
    script.write_text(STUBBORN)
    manager = ProcessManager()
    # The manager drains stdout itself, so read the pids off its signal.
    printed = []
    manager.output.connect(lambda _name, text: printed.append(text))
    manager.start("slam", sys.executable, [str(script)])
    process = manager.processes["slam"]
    assert process.waitForStarted(5000)

    deadline = time.time() + 10
    while time.time() < deadline and "\n" not in "".join(printed):
        app.processEvents()
        time.sleep(0.05)
    parent_pid, child_pid = (int(value) for value in "".join(printed).split())
    assert _alive(parent_pid) and _alive(child_pid)

    manager.shutdown(grace_ms=300)
    assert process.state() == QProcess.NotRunning
    assert _wait_gone([parent_pid, child_pid]) == []


def test_a_process_that_already_exited_is_never_signalled(app):
    """processId() reads 0 once a child is gone, and killpg(0) would signal
    our own group - the GUI would take itself down."""
    manager = ProcessManager()
    manager.start("map_save", "/bin/true", [])
    process = manager.processes["map_save"]
    process.waitForFinished(5000)
    assert process.processId() == 0
    assert ProcessManager._signal_group(process, signal.SIGKILL) is False
