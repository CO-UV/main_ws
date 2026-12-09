"""2-D navigation grid: the map Nav2 plans on, its inflation, and the path.

Two sources feed the same view. The static Nav2 map is available as soon as
post-processing finishes; once the planner is running, /global_costmap/costmap
replaces it and carries the inflation layer NavFn actually plans against.
"""
import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QLabel, QSizePolicy, QVBoxLayout, QWidget

UNKNOWN = QColor("#DDE3EA")
FREE = QColor("#FFFFFF")
# Sequential single hue for the inflation gradient: light near free space,
# saturated at the inscribed band. Never a rainbow.
INFLATION_LOW = np.array([232, 243, 255], dtype=float)   # #E8F3FF
INFLATION_HIGH = np.array([120, 170, 240], dtype=float)  # #78AAF0
INSCRIBED = np.array([70, 96, 132], dtype=float)         # NavFn refuses these
LETHAL = np.array([25, 31, 40], dtype=float)             # #191F28

VEHICLE = QColor("#3182F6")
VICTIM = QColor("#F04452")
PATH = QColor("#1B64DA")
INK = QColor("#191F28")
GRID_BORDER = QColor("#E5E8EB")

INSCRIBED_COST = 253
LETHAL_COST = 254


def costmap_rgb(costs):
    """Colour every cell of an OccupancyGrid-style cost array (-1..100/255)."""
    height, width = costs.shape
    rgb = np.empty((height, width, 3), dtype=np.uint8)
    rgb[...] = (FREE.red(), FREE.green(), FREE.blue())
    unknown = costs < 0
    rgb[unknown] = (UNKNOWN.red(), UNKNOWN.green(), UNKNOWN.blue())
    soft = (costs > 0) & (costs < INSCRIBED_COST)
    if soft.any():
        ratio = (costs[soft].astype(float) / (INSCRIBED_COST - 1))[:, None]
        rgb[soft] = (INFLATION_LOW + (INFLATION_HIGH - INFLATION_LOW) * ratio)
    rgb[costs == INSCRIBED_COST] = INSCRIBED
    rgb[costs >= LETHAL_COST] = LETHAL
    return rgb


def static_map_costs(pgm, free_thresh, occupied_thresh, negate):
    """Turn a map_server PGM into the same cost scale as a live costmap."""
    values = pgm.astype(float) / 255.0
    if not negate:
        values = 1.0 - values
    costs = np.full(pgm.shape, -1, dtype=np.int16)
    costs[values < free_thresh] = 0
    costs[values > occupied_thresh] = LETHAL_COST
    return costs


def read_pgm(path):
    """Binary P5 only, which is what map_saver and this project's exporter write."""
    with open(path, "rb") as stream:
        fields = []
        while len(fields) < 4:
            line = stream.readline()
            if not line:
                raise ValueError(f"Truncated PGM header: {path}")
            text = line.split(b"#")[0].strip()
            if text:
                fields.extend(text.split())
        magic, width, height, maximum = fields[:4]
        if magic != b"P5":
            raise ValueError(f"Only binary P5 PGM is supported: {path}")
        width, height, maximum = int(width), int(height), int(maximum)
        data = stream.read(width * height)
    if len(data) != width * height:
        raise ValueError(f"Short PGM body: {path}")
    pixels = np.frombuffer(data, dtype=np.uint8).reshape(height, width)
    return pixels if maximum == 255 else (pixels * (255 // max(maximum, 1)))


class MapView2D(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("mapView2d")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(20, 16, 20, 12)
        layout.setSpacing(6)
        self.caption = QLabel("2D 내비게이션 맵")
        self.caption.setObjectName("mapCaption")
        self.source = QLabel("대기")
        self.source.setObjectName("mapMeta")
        layout.addWidget(self.caption)
        layout.addWidget(self.source, 0, Qt.AlignLeft)
        layout.addStretch()
        self._image = None
        self._origin = (0.0, 0.0)
        self._resolution = 0.05
        self._markers = {}
        self._path = []

    # --- content -------------------------------------------------------
    def load_static_map(self, yaml_path):
        from pathlib import Path

        import yaml

        yaml_path = Path(yaml_path)
        spec = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        image = yaml_path.parent / spec["image"]
        costs = static_map_costs(
            read_pgm(image),
            float(spec.get("free_thresh", 0.196)),
            float(spec.get("occupied_thresh", 0.65)),
            bool(int(spec.get("negate", 0))),
        )
        # A PGM's first row is the top of the map; grid row 0 is its bottom.
        self._set_grid(costs[::-1], spec["origin"][0], spec["origin"][1],
                       float(spec["resolution"]), "정적 맵")

    def set_costmap(self, message):
        info = message.info
        costs = np.array(message.data, dtype=np.int16).reshape(
            info.height, info.width)
        self._set_grid(costs, info.origin.position.x, info.origin.position.y,
                       info.resolution, "코스트맵 · inflation 포함")

    def _set_grid(self, costs, origin_x, origin_y, resolution, label):
        rgb = costmap_rgb(costs)
        height, width, _ = rgb.shape
        # Flip to image order (row 0 at the top) and keep the buffer alive.
        self._buffer = np.ascontiguousarray(rgb[::-1])
        self._image = QImage(self._buffer.data, width, height,
                             3 * width, QImage.Format_RGB888)
        self._origin = (origin_x, origin_y)
        self._resolution = resolution
        self.source.setText(f"{label}  ·  {width}x{height} @ {resolution:.2f} m")
        self.update()

    def set_markers(self, positions):
        self._markers = dict(positions)
        self.update()

    def set_path(self, poses):
        self._path = [(x, y) for x, y, *_ in poses]
        self.update()

    def clear(self):
        self._image = None
        self._markers = {}
        self._path = []
        self.source.setText("대기")
        self.update()

    # --- painting ------------------------------------------------------
    MARGIN_M = 0.3

    def _world_bounds(self):
        """Everything drawn, not just the grid.

        Nav2 sizes its global costmap to the area it plans in, which can be
        smaller than the map: framing on the grid alone would push the markers
        and the path off the panel.
        """
        xs, ys = [], []
        if self._image is not None:
            xs += [self._origin[0],
                   self._origin[0] + self._image.width() * self._resolution]
            ys += [self._origin[1],
                   self._origin[1] + self._image.height() * self._resolution]
        for position in self._markers.values():
            xs.append(position[0])
            ys.append(position[1])
        for x, y in self._path:
            xs.append(x)
            ys.append(y)
        if not xs:
            return None
        return (min(xs) - self.MARGIN_M, min(ys) - self.MARGIN_M,
                max(xs) + self.MARGIN_M, max(ys) + self.MARGIN_M)

    def _view(self):
        """Screen rect for the world bounds, aspect preserved."""
        top = self.caption.geometry().bottom() + self.source.height() + 14
        area = QRectF(20, top, self.width() - 40, self.height() - top - 14)
        bounds = self._world_bounds()
        if bounds is None or area.width() <= 0 or area.height() <= 0:
            return area, bounds
        span_x = max(bounds[2] - bounds[0], 1e-6)
        span_y = max(bounds[3] - bounds[1], 1e-6)
        scale = min(area.width() / span_x, area.height() / span_y)
        width, height = span_x * scale, span_y * scale
        rect = QRectF(area.x() + (area.width() - width) / 2,
                      area.y() + (area.height() - height) / 2, width, height)
        return rect, bounds

    @staticmethod
    def _project(rect, bounds, x, y):
        scale = rect.width() / max(bounds[2] - bounds[0], 1e-6)
        return QPointF(rect.x() + (x - bounds[0]) * scale,
                       rect.bottom() - (y - bounds[1]) * scale)

    def _grid_rect(self, rect, bounds):
        """Where the grid image itself lands inside the framed view."""
        far_x = self._origin[0] + self._image.width() * self._resolution
        far_y = self._origin[1] + self._image.height() * self._resolution
        top_left = self._project(rect, bounds, self._origin[0], far_y)
        bottom_right = self._project(rect, bounds, far_x, self._origin[1])
        return QRectF(top_left, bottom_right)

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), FREE)
        rect, bounds = self._view()
        if self._image is None:
            painter.setPen(QColor("#B0B8C1"))
            font = QFont(self.font())
            font.setPixelSize(26)
            painter.setFont(font)
            painter.drawText(rect, Qt.AlignCenter, "맵 후처리가 끝나면 표시됩니다")
            painter.end()
            return
        grid = self._grid_rect(rect, bounds)
        painter.setRenderHint(QPainter.SmoothPixmapTransform, False)
        painter.drawImage(grid, self._image)
        painter.setPen(QPen(GRID_BORDER, 1))
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(grid)
        self._draw_path(painter, rect, bounds)
        self._draw_markers(painter, rect, bounds)
        painter.end()

    def _draw_path(self, painter, rect, bounds):
        if len(self._path) < 2:
            return
        points = QPolygonF([self._project(rect, bounds, x, y)
                            for x, y in self._path])
        painter.setPen(QPen(PATH, 5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.setBrush(Qt.NoBrush)
        painter.drawPolyline(points)

    def _draw_markers(self, painter, rect, bounds):
        font = QFont(self.font())
        font.setPixelSize(26)
        font.setWeight(QFont.Black)
        painter.setFont(font)
        for role, label, colour in (("vehicle", "UGV", VEHICLE),
                                    ("victim", "SURVIVOR", VICTIM)):
            position = self._markers.get(role)
            if position is None:
                continue
            point = self._project(rect, bounds, position[0], position[1])
            painter.setPen(QPen(QColor("#FFFFFF"), 2))
            painter.setBrush(colour)
            painter.drawEllipse(point, 8, 8)
            painter.setPen(colour)
            span = painter.fontMetrics().horizontalAdvance(label)
            left = point.x() + 12
            if left + span > self.width() - 12:
                left = point.x() - 12 - span
            painter.drawText(QPointF(left, point.y() + 5), label)
