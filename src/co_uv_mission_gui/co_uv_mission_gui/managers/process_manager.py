import os
import shutil
import signal

from PyQt5.QtCore import QObject, QProcess, QTimer, pyqtSignal


class ProcessManager(QObject):
    finished = pyqtSignal(str, int)
    output = pyqtSignal(str, str)
    started = pyqtSignal(str, int)

    def __init__(self, parent=None):
        super().__init__(parent)
        # The finished map and the global path are drawn in-process by
        # MapView3D, so no viewer processes are launched for them.
        self.processes = {name: None for name in (
            "decompressor", "slam", "bag", "live_rviz", "map_save", "postprocess",
            "path",
        )}

    def start(self, name, program, arguments):
        if name not in self.processes:
            raise KeyError(name)
        current = self.processes[name]
        if current and current.state() != QProcess.NotRunning:
            raise RuntimeError(f"{name} is already running")
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda n=name, p=process: self.output.emit(n, bytes(p.readAllStandardOutput()).decode(errors="replace"))
        )
        process.finished.connect(lambda code, _status, n=name: self.finished.emit(n, code))
        process.started.connect(
            lambda n=name, p=process: self.started.emit(n, int(p.processId())))
        self.processes[name] = process
        # `setsid` gives the launched ROS tree its
        # own process group without involving a shell.
        setsid = shutil.which("setsid")
        if not setsid:
            raise RuntimeError("setsid is required for safe ROS process cleanup")
        process.start(setsid, [program, *arguments])

    def stop(self, name, timeout_ms=5000):
        process = self.processes.get(name)
        if not process or process.state() == QProcess.NotRunning:
            return
        if not self._signal_group(process, signal.SIGINT):
            return
        QTimer.singleShot(timeout_ms, lambda p=process: self._terminate_if_running(p))

    @classmethod
    def _terminate_if_running(cls, process):
        if process.state() == QProcess.NotRunning:
            return
        if not cls._signal_group(process, signal.SIGTERM):
            return
        QTimer.singleShot(2000, lambda: cls._kill_group_if_running(process))

    @classmethod
    def _kill_group_if_running(cls, process):
        """Last resort. QProcess.kill() would only reach the direct child and
        leave the rest of a ros2 launch tree republishing behind our back."""
        if process.state() != QProcess.NotRunning:
            cls._signal_group(process, signal.SIGKILL)

    @staticmethod
    def _signal_group(process, sig):
        """Signal the child's whole process group; True if the signal landed.

        `setsid` makes each child a group leader, so its pid is normally its
        pgid - but read the group back rather than assume it, and never signal
        our own group, which would take the GUI down with its children.
        """
        pid = int(process.processId())
        if pid <= 0:
            return False
        try:
            group = os.getpgid(pid)
        except (ProcessLookupError, PermissionError):
            return False
        if group == os.getpgrp():
            return False
        try:
            os.killpg(group, sig)
        except ProcessLookupError:
            return False
        return True

    def stop_all(self):
        for name in self.processes:
            self.stop(name)

    def shutdown(self, grace_ms=2500):
        """Synchronously reap every child while the Qt event loop still exists."""
        running = [p for p in self.processes.values()
                   if p and p.state() != QProcess.NotRunning]
        for process in running:
            self._signal_group(process, signal.SIGINT)
        for process in running:
            process.waitForFinished(grace_ms)
        for process in running:
            if process.state() != QProcess.NotRunning:
                self._signal_group(process, signal.SIGTERM)
                process.waitForFinished(1000)
            if process.state() != QProcess.NotRunning:
                # The group, not just the child: an orphaned ROS node keeps
                # publishing and would fight the next run for its topics.
                self._signal_group(process, signal.SIGKILL)
                process.waitForFinished(500)
