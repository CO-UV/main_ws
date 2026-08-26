"""Safe experiment naming and persistent session paths."""

import json
import re
from datetime import datetime
from pathlib import Path
from typing import Any, Dict

from .models import SessionPaths


_NAME_RE = re.compile(r"^[0-9A-Za-z가-힣._-]{1,64}$")


def validate_map_name(name: str) -> str:
    cleaned = name.strip()
    if not _NAME_RE.fullmatch(cleaned) or cleaned in {".", ".."}:
        raise ValueError(
            "맵 이름은 1~64자의 한글, 영문, 숫자, '.', '_' 또는 '-'만 사용할 수 있습니다."
        )
    return cleaned


def workspace_from_environment() -> Path:
    import os

    configured = os.environ.get("MAIN_WS")
    if configured:
        return Path(configured).expanduser().resolve()
    candidate = Path.home() / "main_ws"
    if candidate.exists():
        return candidate.resolve()
    return Path.cwd().resolve()


def create_session_paths(root: Path, name: str) -> SessionPaths:
    safe_name = validate_map_name(name)
    directory = (root / safe_name).resolve()
    if root.resolve() not in directory.parents:
        raise ValueError("맵 저장 경로가 허용된 디렉터리를 벗어났습니다.")
    directory.mkdir(parents=True, exist_ok=True)
    return _session_paths(safe_name, directory)


def load_existing_session_paths(root: Path, directory: Path) -> SessionPaths:
    """Validate an existing map directory without creating or changing it."""
    root = root.resolve()
    directory = directory.resolve()
    if not directory.is_dir():
        raise FileNotFoundError(f"맵 폴더가 없습니다: {directory}")
    if root not in directory.parents:
        raise ValueError(f"{root} 아래의 맵 폴더만 불러올 수 있습니다.")
    safe_name = validate_map_name(directory.name)
    database = directory / "rtabmap.db"
    if not database.is_file():
        raise FileNotFoundError(
            f"선택한 폴더에 rtabmap.db가 없습니다: {directory}"
        )
    return _session_paths(safe_name, directory)


def _session_paths(name: str, directory: Path) -> SessionPaths:
    tag = datetime.now().strftime("%Y%m%d_%H%M%S")
    return SessionPaths(
        name=name,
        directory=directory,
        database=directory / "rtabmap.db",
        log=directory / f"ros_{tag}.log",
        events=directory / f"events_{tag}.jsonl",
        metadata=directory / f"session_{tag}.json",
        summary=directory / f"summary_{tag}.json",
    )


def write_json(path: Path, payload: Dict[str, Any]) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, default=str) + "\n",
        encoding="utf-8",
    )
