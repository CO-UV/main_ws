"""Launch and stop the complete ROS 2 SLAM process group safely."""

import os
import queue
import signal
import subprocess
import threading
from pathlib import Path
from typing import Dict, List, Optional, Union


ProcessMessage = Dict[str, Union[str, int]]


class SlamProcessManager:
    def __init__(self, messages: "queue.Queue[ProcessMessage]") -> None:
        self.messages = messages
        self.process: Optional[subprocess.Popen[str]] = None
        self._log_handle = None

    @property
    def running(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def start(self, arguments: List[str], log_path: Path, cwd: Path) -> None:
        if self.running:
            raise RuntimeError("SLAM is already running")
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self._log_handle = log_path.open("a", encoding="utf-8", buffering=1)
        command = ["ros2", "launch", "uav_slam", "slam_bringup.launch.py"]
        command.extend(arguments)
        try:
            process = subprocess.Popen(
                command,
                cwd=str(cwd),
                env=os.environ.copy(),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                start_new_session=True,
            )
        except Exception:
            self._log_handle.close()
            self._log_handle = None
            raise
        self.process = process
        log_handle = self._log_handle
        threading.Thread(
            target=self._read_output,
            args=(process, log_handle),
            daemon=True,
        ).start()

    def _read_output(self, process, log_handle) -> None:
        assert process.stdout is not None
        try:
            for line in process.stdout:
                log_handle.write(line)
                self.messages.put({"type": "line", "text": line})
            return_code = process.wait()
            self.messages.put({"type": "exit", "return_code": return_code})
        finally:
            log_handle.close()
            if self._log_handle is log_handle:
                self._log_handle = None

    def request_stop(self) -> None:
        if self.running and self.process is not None:
            os.killpg(self.process.pid, signal.SIGINT)

    def force_stop(self) -> None:
        if self.running and self.process is not None:
            os.killpg(self.process.pid, signal.SIGTERM)
