"""Embedded 3-D mission map: aligned cloud, confirmed markers, global path.

VTK draws straight into the Qt widget's own child X window instead of creating
a top-level window that has to be reparented, so this survives compositors
(GNOME/XWayland among them) that pull every X top-level back to the root.
"""
import json
from pathlib import Path

import numpy as np
import vtkmodules.all as vtk
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)
from vtkmodules.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor

# Roles as the ArUco detector writes them, plus the mission GUI's own names.
BLUE = (0.192, 0.510, 0.965)
RED = (0.941, 0.267, 0.322)
ROLE_COLORS = {"ugv": BLUE, "vehicle": BLUE, "survivor": RED, "victim": RED}
UNKNOWN_COLOR = (1.00, 0.60, 0.00)
PATH_COLOR = BLUE
# Start and goal wear the roles they stand for, which also keeps the
# scene to blue/red/amber - no green/red pair to confuse at ~7 deltaE.
START_COLOR = BLUE
GOAL_COLOR = RED
# The cloud keeps its own RGB and runs mid-to-dark (median luminance ~105 of
# 255), so a white canvas washed it out. A mid-light slate holds contrast for
# the dark bulk of the points without losing the bright ones.
BACKGROUND = (0.776, 0.812, 0.851)
BACKGROUND_TOP = (0.890, 0.910, 0.933)
LABEL_INK = (0.306, 0.349, 0.408)
#: Clearance between the path line and the ground under it. The cloud has real
#: thickness, so a line exactly on the surface disappears into it.
PATH_LIFT_M = 0.05
#: How far to look for a mapped cell around a pose that sits over a hole.
#: Deliberately small: it is meant to bridge the odd missing cell inside
#: mapped ground, not to reach across an unmapped region. Reaching further
#: lets two neighbouring poses borrow heights from opposite sides of a
#: coverage boundary, which drew a 0.69 m cliff in the middle of a flat lot.
#: A real gap returns nothing and is ramped across instead.
SURFACE_SEARCH_M = 0.10


class MapView3D(QWidget):
    """Renders one mission's post-processed map without an RViz process."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("mapView3d")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        bar = QHBoxLayout()
        bar.setContentsMargins(20, 16, 16, 12)
        bar.setSpacing(10)
        self.caption = QLabel("3D 미션 맵")
        self.caption.setObjectName("mapCaption")
        self.meta = QLabel()
        self.meta.setObjectName("mapMeta")
        bar.addWidget(self.caption)
        bar.addWidget(self.meta)
        bar.addStretch()
        for text, slot in (
            ("전체 보기", self.reset_view),
            ("위에서", self.top_view),
            ("비스듬히", self.iso_view),
        ):
            button = QPushButton(text)
            button.setObjectName("mapButton")
            button.setCursor(Qt.PointingHandCursor)
            button.clicked.connect(slot)
            bar.addWidget(button)
        layout.addLayout(bar)

        self.vtk_widget = QVTKRenderWindowInteractor(self)
        layout.addWidget(self.vtk_widget, 1)
        self.renderer = vtk.vtkRenderer()
        self.renderer.SetBackground(*BACKGROUND)
        self.renderer.SetBackground2(*BACKGROUND_TOP)
        self.renderer.GradientBackgroundOn()
        self.vtk_widget.GetRenderWindow().AddRenderer(self.renderer)
        self.interactor = self.vtk_widget.GetRenderWindow().GetInteractor()
        self.interactor.SetInteractorStyle(vtk.vtkInteractorStyleTrackballCamera())

        axes = vtk.vtkAxesActor()
        axes.SetTotalLength(0.6, 0.6, 0.6)
        for caption in (axes.GetXAxisCaptionActor2D(),
                        axes.GetYAxisCaptionActor2D(),
                        axes.GetZAxisCaptionActor2D()):
            caption.GetCaptionTextProperty().SetColor(*LABEL_INK)
            caption.GetCaptionTextProperty().ShadowOff()
        self.orientation = vtk.vtkOrientationMarkerWidget()
        self.orientation.SetOrientationMarker(axes)
        self.orientation.SetInteractor(self.interactor)
        self.orientation.SetViewport(0.0, 0.0, 0.16, 0.24)

        self._marker_note = ""
        self._path_note = ""
        self._started = False
        self._cloud_actor = None
        self._marker_actors = []
        self._path_actors = []
        # Flat at the origin until a manifest brings the mission's own raster.
        self._surface = MappedSurface(0.0)

    # --- lifecycle -----------------------------------------------------
    def showEvent(self, event):
        super().showEvent(event)
        if not self._started:
            self._started = True
            self.interactor.Initialize()
            self.orientation.EnabledOn()
            self.orientation.InteractiveOff()
            self.render()

    def shutdown(self):
        """Release the GL context before Qt tears the widget down."""
        if self._started:
            self.orientation.EnabledOff()
            self.vtk_widget.Finalize()
            self._started = False

    def render(self):
        self.vtk_widget.GetRenderWindow().Render()

    # --- content -------------------------------------------------------
    def load_manifest(self, manifest_path):
        """Show the aligned cloud and confirmed markers of one mission.

        Returns the marker records it drew. Raises on an unusable manifest so
        the caller can route the mission into its ERROR state.
        """
        payload = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
        # The full aligned 3-D cloud, matching the old "all maps" RViz view.
        # The 2.5-D surface stays an input asset for Nav2 only.
        cloud = Path(payload["raw_aligned_cloud"])
        if not cloud.is_file():
            raise FileNotFoundError(cloud)
        self._surface = MappedSurface.from_manifest(payload)
        self._show_cloud(cloud)
        markers = payload.get("markers") or []
        self._show_markers(markers)
        self._marker_note = f"마커 {len(markers)}개"
        self._update_meta()
        self.reset_view()
        return markers

    def _show_cloud(self, cloud_path):
        if self._cloud_actor is not None:
            self.renderer.RemoveActor(self._cloud_actor)
            self._cloud_actor = None
        reader = vtk.vtkPLYReader()
        reader.SetFileName(str(cloud_path))
        reader.Update()
        # rtabmap-export writes points with no cells; without vertex cells the
        # mapper draws nothing and the actor reports inverted (empty) bounds.
        vertices = vtk.vtkVertexGlyphFilter()
        vertices.SetInputData(reader.GetOutput())
        vertices.Update()
        poly = vertices.GetOutput()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(poly)
        if poly.GetPointData().GetAbstractArray("RGB") is not None:
            # Loaded but not active by default, and needs direct scalars or
            # VTK maps the bytes through a lookup table instead.
            poly.GetPointData().SetActiveScalars("RGB")
            mapper.SetScalarModeToUsePointData()
            mapper.SetColorModeToDirectScalars()
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetRepresentationToPoints()
        actor.GetProperty().SetPointSize(4)
        self.renderer.AddActor(actor)
        self._cloud_actor = actor

    def _show_markers(self, markers):
        for actor in self._marker_actors:
            self.renderer.RemoveActor(actor)
        self._marker_actors = []
        for marker in markers:
            position = marker.get("aligned_position_m")
            if not position:
                continue
            x, y, z = position
            role = str(marker.get("role", "unknown"))
            color = ROLE_COLORS.get(role, UNKNOWN_COLOR)
            sphere = vtk.vtkSphereSource()
            sphere.SetCenter(x, y, z)
            sphere.SetRadius(0.055)
            sphere.SetThetaResolution(24)
            sphere.SetPhiResolution(24)
            sphere.Update()
            mapper = vtk.vtkPolyDataMapper()
            mapper.SetInputData(sphere.GetOutput())
            body = vtk.vtkActor()
            body.SetMapper(mapper)
            body.GetProperty().SetColor(*color)
            label = vtk.vtkBillboardTextActor3D()
            label.SetPosition(x, y, z + 0.13)
            label.SetInput(f"{role}  ID {marker.get('marker_id', '?')}")
            label.GetTextProperty().SetFontSize(36)
            label.GetTextProperty().SetBold(True)
            # Centred on the marker, so the label grows both ways instead of
            # running off the right edge of the viewport.
            label.GetTextProperty().SetJustificationToCentered()
            label.GetTextProperty().ShadowOff()
            label.GetTextProperty().SetColor(*[c * 0.78 for c in color])
            for actor in (body, label):
                self.renderer.AddActor(actor)
                self._marker_actors.append(actor)

    def show_path(self, poses):
        """Draw the Nav2 global path. Planar poses ride on the map surface."""
        for actor in self._path_actors:
            self.renderer.RemoveActor(actor)
        self._path_actors = []
        points = path_points(poses, self._surface)
        if len(points) < 2:
            self.render()
            return
        vtk_points = vtk.vtkPoints()
        for point in points:
            vtk_points.InsertNextPoint(*point)
        line = vtk.vtkPolyLine()
        line.GetPointIds().SetNumberOfIds(len(points))
        for index in range(len(points)):
            line.GetPointIds().SetId(index, index)
        cells = vtk.vtkCellArray()
        cells.InsertNextCell(line)
        poly = vtk.vtkPolyData()
        poly.SetPoints(vtk_points)
        poly.SetLines(cells)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(poly)
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*PATH_COLOR)
        actor.GetProperty().SetLineWidth(4)
        self.renderer.AddActor(actor)
        self._path_actors.append(actor)
        for point, color in ((points[0], START_COLOR),
                             (points[-1], GOAL_COLOR)):
            sphere = vtk.vtkSphereSource()
            sphere.SetCenter(*point)
            sphere.SetRadius(0.045)
            sphere.Update()
            end_mapper = vtk.vtkPolyDataMapper()
            end_mapper.SetInputData(sphere.GetOutput())
            end = vtk.vtkActor()
            end.SetMapper(end_mapper)
            end.GetProperty().SetColor(*color)
            self.renderer.AddActor(end)
            self._path_actors.append(end)
        self._path_note = f"경로 {len(points)}점"
        self._update_meta()
        self.render()

    def _update_meta(self):
        self.meta.setText(
            "  ·  ".join(note for note in (self._marker_note, self._path_note)
                         if note))

    def clear(self):
        for actor in [self._cloud_actor, *self._marker_actors, *self._path_actors]:
            if actor is not None:
                self.renderer.RemoveActor(actor)
        self._cloud_actor = None
        self._marker_actors = []
        self._path_actors = []
        self._marker_note = ""
        self._path_note = ""
        self._update_meta()
        self.render()

    # --- camera --------------------------------------------------------
    def reset_view(self):
        self.iso_view()

    def iso_view(self):
        self._frame((0.9, -1.2, 0.8), (0, 0, 1))

    def top_view(self):
        self._frame((0.0, 0.0, 1.0), (0, 1, 0))

    def _frame(self, direction, view_up):
        """Point the camera along `direction`, then fit the scene into it."""
        bounds = self.renderer.ComputeVisiblePropBounds()
        if bounds[1] < bounds[0]:
            return
        center = [(bounds[0] + bounds[1]) / 2,
                  (bounds[2] + bounds[3]) / 2,
                  (bounds[4] + bounds[5]) / 2]
        span = max(bounds[1] - bounds[0], bounds[3] - bounds[2],
                   bounds[5] - bounds[4], 1.0)
        camera = self.renderer.GetActiveCamera()
        camera.SetFocalPoint(*center)
        camera.SetPosition(*[c + d * span for c, d in zip(center, direction)])
        camera.SetViewUp(*view_up)
        # ResetCamera keeps the view direction and only pulls back far enough
        # to hold every actor, so the framing stays the same run to run.
        self.renderer.ResetCamera()
        # Marker labels are billboards that reach past the actor bounds
        # ResetCamera fits, so pull back a little to keep them on screen.
        camera.Zoom(0.62)
        self.renderer.ResetCameraClippingRange()
        self.render()


class MappedSurface:
    """Ground height under any XY, read from the mission's 2.5D raster.

    Falls back to one flat height when the raster is missing, which is what
    this used to do everywhere.
    """

    def __init__(self, fallback_z, heights=None, lower_left=None, resolution=None):
        self.fallback_z = float(fallback_z)
        self.heights = heights
        self.lower_left = lower_left
        self.resolution = resolution

    @classmethod
    def from_manifest(cls, payload):
        fallback = _median_elevation(payload)
        metadata = payload.get("map_metadata") or {}
        surface = metadata.get("rviz_surface")
        grid = metadata.get("grid") or {}
        if not surface:
            return cls(fallback)
        raster = Path(surface).parent / "height_map.npz"
        try:
            with np.load(raster) as archive:
                # The top of each cell, not its median: the cloud drawn here
                # keeps every point in the cell, so the median sits inside the
                # thickness of the surface rather than on it.
                heights = archive["top_elevation_m"]
                resolution = float(archive["resolution_m"])
                lower_left = archive["lower_left_xy_m"].astype(float)
        except (OSError, KeyError, ValueError):
            return cls(fallback)
        if heights.ndim != 2 or resolution <= 0:
            return cls(fallback)
        del grid
        return cls(fallback, heights, lower_left, resolution)

    def height_at(self, x, y):
        """Mapped ground height under a point, or None where nothing was seen."""
        if self.heights is None:
            return self.fallback_z
        # Ring 0 is the pose's own cell, so a raster coarser than the search
        # distance correctly looks no further than the cell itself.
        rings = int(SURFACE_SEARCH_M / self.resolution)
        column = int((x - self.lower_left[0]) / self.resolution)
        row = int((y - self.lower_left[1]) / self.resolution)
        height, width = self.heights.shape
        for ring in range(rings + 1):
            best = None
            for offset_row in range(-ring, ring + 1):
                for offset_column in range(-ring, ring + 1):
                    if ring and max(abs(offset_row), abs(offset_column)) != ring:
                        continue
                    sample_row, sample_column = row + offset_row, column + offset_column
                    if not (0 <= sample_row < height and 0 <= sample_column < width):
                        continue
                    value = self.heights[sample_row, sample_column]
                    if not np.isfinite(value):
                        continue
                    distance = offset_row ** 2 + offset_column ** 2
                    if best is None or distance < best[0]:
                        best = (distance, float(value))
            if best is not None:
                return best[1]
        return None


def path_points(poses, surface, lift=PATH_LIFT_M):
    """Nav2 plans in 2-D, so a planar pose is laid on the mapped surface.

    One height for the whole path buries it. On this site the ground under
    the route spans 0.77 m while the median it was being drawn at is a single
    number, so a third of the line ran under the surface -- 0.30 m down at the
    median, 0.68 m at the worst point. Each pose takes the height of the cell
    it is actually over.

    A pose that already carries a real height is left alone. Over ground
    nothing mapped -- the route is allowed to cross unknown space -- the line
    ramps between the heights either side of the gap. Holding one height
    across the gap instead leaves a step where the map resumes: on this site
    that step was 0.69 m, a cliff in the middle of a flat lot.
    """
    sampled = []
    for x, y, z in poses:
        if abs(z) > 1e-6:
            sampled.append(z)
        else:
            found = surface.height_at(x, y)
            sampled.append(None if found is None else found + lift)
    _fill_gaps(sampled, surface.fallback_z + lift)
    return [(x, y, height) for (x, y, _), height in zip(poses, sampled)]


def _fill_gaps(heights, fallback):
    """Bridge runs of unmapped poses in place, so the line stays smooth."""
    known = [index for index, value in enumerate(heights) if value is not None]
    if not known:
        heights[:] = [fallback] * len(heights)
        return
    for index in range(known[0]):
        heights[index] = heights[known[0]]
    for index in range(known[-1] + 1, len(heights)):
        heights[index] = heights[known[-1]]
    for before, after in zip(known, known[1:]):
        span = after - before
        if span < 2:
            continue
        rise = heights[after] - heights[before]
        for step in range(1, span):
            heights[before + step] = heights[before] + rise * step / span


def _median_elevation(payload):
    """Height to lay a planar Nav2 path on, so it sits on the mapped surface."""
    percentiles = (payload.get("map_metadata") or {}).get(
        "elevation_m_percentiles"
    ) or {}
    value = percentiles.get("p50")
    return float(value) if value is not None else 0.0
