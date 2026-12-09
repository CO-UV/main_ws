import time
from collections import deque


class TopicRate:
    def __init__(self, window_seconds=3.0, stale_seconds=2.0, clock=time.monotonic):
        self.window_seconds = window_seconds
        self.stale_seconds = stale_seconds
        self.clock = clock
        self.arrivals = deque()

    def mark(self, stamp=None):
        now = self.clock() if stamp is None else stamp
        self.arrivals.append(now)
        while self.arrivals and now - self.arrivals[0] > self.window_seconds:
            self.arrivals.popleft()

    def hz(self, now=None):
        now = self.clock() if now is None else now
        if not self.arrivals or now - self.arrivals[-1] > self.stale_seconds:
            return 0.0
        if len(self.arrivals) < 2:
            return 0.0
        elapsed = self.arrivals[-1] - self.arrivals[0]
        return (len(self.arrivals) - 1) / elapsed if elapsed > 0 else 0.0
