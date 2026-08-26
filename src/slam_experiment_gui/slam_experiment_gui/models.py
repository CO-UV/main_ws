"""Shared data models for experiment sessions and interpreted events."""

from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional


def _timestamp_now() -> str:
    return datetime.now().isoformat(timespec="milliseconds")


@dataclass
class SlamEvent:
    kind: str
    severity: str
    title: str
    detail: str
    source: str = "log"
    confidence: str = "high"
    timestamp: str = field(default_factory=_timestamp_now)
    raw: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class SessionPaths:
    name: str
    directory: Path
    database: Path
    log: Path
    events: Path
    metadata: Path
    summary: Path


@dataclass
class RosSignal:
    kind: str
    ref_id: int = 0
    related_id: int = 0
    map_id: int = -1
    stamp_monotonic: Optional[float] = None
    detail: str = ""
