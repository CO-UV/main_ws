"""Screen split for the dashboard and per-run RViz window geometry."""
import re
import tempfile
from pathlib import Path


def positioned_config(source: Path, x: int, y: int, width: int, height: int) -> Path:
    text = source.read_text(encoding="utf-8")
    block = (
        "Window Geometry:\n"
        f"  Height: {max(480, int(height))}\n"
        f"  Width: {max(640, int(width))}\n"
        f"  X: {int(x)}\n"
        f"  Y: {int(y)}\n"
    )
    text = re.sub(r"Window Geometry:\n(?:  .+\n)*\Z", block, text)
    if "Window Geometry:" not in text:
        text = text.rstrip() + "\n" + block
    directory = Path(tempfile.gettempdir()) / "co_uv_mission_gui"
    directory.mkdir(parents=True, exist_ok=True)
    target = directory / f"positioned_{source.name}"
    target.write_text(text, encoding="utf-8")
    return target


DASHBOARD_SHARE = 0.42


def screen_split(area, dashboard_minimum=680):
    """Left share for the RViz window, right share for the dashboard.

    Both windows are placed from this one rule so the RViz process the GUI
    launches lands beside the dashboard instead of on top of it.
    """
    dashboard_width = max(dashboard_minimum, int(area.width() * DASHBOARD_SHARE))
    dashboard_width = min(dashboard_width, area.width())
    rviz_width = max(0, area.width() - dashboard_width)
    rviz = (area.x(), area.y(), rviz_width, area.height())
    dashboard = (area.x() + rviz_width, area.y(), dashboard_width, area.height())
    return rviz, dashboard


MIN_RVIZ_WIDTH = 640


def free_side(area, frame, minimum=MIN_RVIZ_WIDTH):
    """The band of `area` beside `frame`, on whichever side has more room.

    Derived from the dashboard's real geometry rather than recomputed from the
    split, so the RViz window lands opposite the dashboard even when that has
    been moved, resized, or opened on a different screen than the primary one.
    Returns None when neither side has room worth using.
    """
    left = frame.left() - area.left()
    right = area.right() - frame.right()
    if max(left, right) < minimum:
        return None
    if left >= right:
        return (area.x(), area.y(), left, area.height())
    return (frame.right() + 1, area.y(), right, area.height())
