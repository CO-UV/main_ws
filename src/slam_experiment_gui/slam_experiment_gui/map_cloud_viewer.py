"""Export every RTAB-Map session to one cloud and display it in RViz."""

import argparse
import fcntl
import hashlib
import json
import os
import re
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path
from typing import List, Optional, Sequence

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

from .elevation_map import (
    GROUND_RADIUS_M,
    MARKER_CLEARANCE_M,
    MIN_OBSTACLE_HEIGHT_M,
    build_2p5d_map,
    build_nav2_map,
    output_directory_name,
)
from .horizontal_alignment import DEFAULT_OPTIMIZATION, build_horizontal_cloud
from .marker_map import build_direct_marker_overlay, build_marker_overlay


RVIZ_CLOUD_TOPIC = "/rtabmap_db/cloud_all"
RVIZ_MARKER_TOPIC = "/rtabmap_db/markers"
NAV2_SESSION_LOCK = Path(
    f"/tmp/slam_experiment_gui_nav2_{os.getuid()}.lock"
)


def _nav2_viewer_process(pid: int) -> bool:
    """Return True only for this package's executable Nav2 viewer process."""
    try:
        process = Path(f"/proc/{pid}")
        if process.stat().st_uid != os.getuid():
            return False
        arguments = (process / "cmdline").read_bytes().split(b"\0")
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return False
    return (
        b"--nav2-plan" in arguments
        and any(item.endswith(b"/slam_map_viewer") for item in arguments)
    )


def _running_nav2_viewers(exclude_pid: int) -> List[int]:
    result = []
    for process in Path("/proc").iterdir():
        if not process.name.isdigit():
            continue
        pid = int(process.name)
        if pid != exclude_pid and _nav2_viewer_process(pid):
            result.append(pid)
    return result


def _stop_previous_nav2_viewers(timeout: float = 10.0) -> None:
    """Gracefully stop old GUI Nav2 viewers that predate the session lock."""
    previous = _running_nav2_viewers(os.getpid())
    if not previous:
        return
    print(
        f"Stopping previous Nav2 map viewer processes: {previous}", flush=True
    )
    for pid in previous:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not any(_nav2_viewer_process(pid) for pid in previous):
            return
        time.sleep(0.1)
    remaining = [pid for pid in previous if _nav2_viewer_process(pid)]
    raise RuntimeError(
        f"Previous Nav2 viewers did not stop cleanly: {remaining}"
    )


class Nav2SessionLease:
    """Ensure only one GUI-owned Nav2 map publishes on the global topics."""

    def __init__(
        self,
        database: Path,
        lock_path: Path = NAV2_SESSION_LOCK,
        preempt_previous: bool = True,
        timeout: float = 10.0,
    ) -> None:
        self.stream = lock_path.open("a+", encoding="utf-8")
        deadline = time.monotonic() + timeout
        preempt_sent = False
        while True:
            try:
                fcntl.flock(
                    self.stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB
                )
                break
            except BlockingIOError:
                owner = self._owner()
                owner_pid = int(owner.get("pid", 0))
                if (
                    preempt_previous
                    and not preempt_sent
                    and owner_pid != os.getpid()
                    and _nav2_viewer_process(owner_pid)
                ):
                    print(
                        "Replacing active Nav2 map "
                        f"{owner.get('database', '<unknown>')} "
                        f"(pid {owner_pid})...",
                        flush=True,
                    )
                    try:
                        os.kill(owner_pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    preempt_sent = True
                if time.monotonic() >= deadline:
                    self.stream.close()
                    raise RuntimeError(
                        "Another Nav2 map viewer is still active. "
                        "Close its RViz window and try again."
                    )
                time.sleep(0.1)

        self.stream.seek(0)
        self.stream.truncate()
        json.dump(
            {"pid": os.getpid(), "database": str(database.resolve())},
            self.stream,
        )
        self.stream.flush()

    def _owner(self):
        try:
            self.stream.seek(0)
            return json.load(self.stream)
        except (json.JSONDecodeError, OSError, ValueError):
            return {}

    def close(self) -> None:
        if self.stream.closed:
            return
        fcntl.flock(self.stream.fileno(), fcntl.LOCK_UN)
        self.stream.close()


def export_command(
    database: Path,
    output_dir: Path,
    output_name: str,
    optimization: int,
    decimation: int,
    voxel: float,
    max_range: float,
) -> List[str]:
    command = [
        "rtabmap-export",
        "--cloud",
        "--opt",
        str(optimization),
        "--decimation",
        str(decimation),
        "--voxel",
        str(voxel),
        "--max_range",
        str(max_range),
        "--output",
        output_name,
        "--output_dir",
        str(output_dir),
        str(database),
    ]
    return command


def cloud_path(output_dir: Path, output_name: str) -> Path:
    return output_dir / f"{output_name}_cloud.ply"


def viewer_topic(database: Path, process_id: Optional[int] = None) -> str:
    """Return a private cloud topic for one database viewer process."""
    slug = re.sub(r"[^A-Za-z0-9_]", "_", database.parent.name).strip("_")
    slug = (slug or "map")[:32]
    digest = hashlib.sha1(str(database.resolve()).encode("utf-8")).hexdigest()[:8]
    pid = os.getpid() if process_id is None else process_id
    return f"/rtabmap_db/session_{slug}_{digest}_{pid}/cloud_all"


def marker_topic(cloud_topic: str) -> str:
    """Return the marker topic that pairs with one viewer's cloud topic."""
    return cloud_topic.rsplit("/", 1)[0] + "/markers"


def rviz_command(rviz_config: Path, topic: str) -> List[str]:
    """Start RViz with its cloud and marker topics remapped to this viewer."""
    return [
        "rviz2",
        "-d",
        str(rviz_config),
        "--ros-args",
        "-r",
        f"{RVIZ_CLOUD_TOPIC}:={topic}",
        "-r",
        f"{RVIZ_MARKER_TOPIC}:={marker_topic(topic)}",
    ]


def nav2_launch_command(
    map_yaml: Path, topic: str, launch_rviz: bool = True
) -> List[str]:
    """Start the UGV path-only Nav2 stack for one generated map."""
    return [
        "ros2",
        "launch",
        "ugv_bringup",
        "ugv_nav2_planning.launch.py",
        f"map:={map_yaml}",
        f"cloud_topic:={topic}",
        f"launch_rviz:={'true' if launch_rviz else 'false'}",
    ]


def load_ply(path: Path):
    """Load the binary PLY layout emitted by rtabmap-export."""
    with path.open("rb") as stream:
        vertex_count: Optional[int] = None
        properties = []
        in_vertices = False
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f"Invalid PLY header: {path}")
            text = line.decode("ascii").strip()
            if text == "format binary_little_endian 1.0":
                pass
            elif text.startswith("format "):
                raise RuntimeError("Only binary little-endian PLY is supported")
            elif text.startswith("element vertex "):
                vertex_count = int(text.split()[-1])
                in_vertices = True
            elif text.startswith("element "):
                in_vertices = False
            elif in_vertices and text.startswith("property "):
                properties.append(tuple(text.split()[1:]))
            elif text == "end_header":
                break

        if vertex_count is None:
            raise RuntimeError(f"PLY has no vertices: {path}")
        expected = [
            ("float", "x"),
            ("float", "y"),
            ("float", "z"),
            ("uchar", "red"),
            ("uchar", "green"),
            ("uchar", "blue"),
            ("float", "nx"),
            ("float", "ny"),
            ("float", "nz"),
            ("float", "curvature"),
        ]
        if properties != expected:
            raise RuntimeError(f"Unsupported PLY vertex layout: {properties}")

        source = struct.Struct("<fffBBBffff")
        target = struct.Struct("<fffI")
        output = bytearray(vertex_count * target.size)
        for index in range(vertex_count):
            raw = stream.read(source.size)
            if len(raw) != source.size:
                raise RuntimeError(f"Truncated PLY vertex data: {path}")
            x, y, z, red, green, blue, *_ = source.unpack(raw)
            rgb = (red << 16) | (green << 8) | blue
            target.pack_into(output, index * target.size, x, y, z, rgb)
    return vertex_count, bytes(output)


def marker_array_message(markers: Sequence[dict], frame_id: str = "map"):
    """Build the RViz overlay for markers already carried onto the map."""
    from visualization_msgs.msg import Marker, MarkerArray

    role_colors = {
        "ugv": (0.20, 0.60, 1.00),
        "survivor": (1.00, 0.25, 0.25),
    }
    array = MarkerArray()
    for index, marker in enumerate(markers):
        red, green, blue = role_colors.get(marker.get("role"), (0.85, 0.85, 0.20))
        size = float(marker.get("marker_length_m") or 0.18)
        position = marker["aligned_position_m"]
        orientation = marker["aligned_orientation_xyzw"]

        body = Marker()
        body.header = Header(frame_id=frame_id)
        body.ns = "aruco_markers"
        body.id = index * 2
        body.type = Marker.CUBE
        body.action = Marker.ADD
        body.pose.position.x, body.pose.position.y, body.pose.position.z = position
        (
            body.pose.orientation.x,
            body.pose.orientation.y,
            body.pose.orientation.z,
            body.pose.orientation.w,
        ) = orientation
        body.scale.x = size
        body.scale.y = size
        body.scale.z = 0.02
        body.color.r, body.color.g, body.color.b, body.color.a = red, green, blue, 0.9

        label = Marker()
        label.header = Header(frame_id=frame_id)
        label.ns = "aruco_markers"
        label.id = index * 2 + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = position[0]
        label.pose.position.y = position[1]
        label.pose.position.z = position[2] + 0.30
        label.pose.orientation.w = 1.0
        label.scale.z = 0.25
        label.color.r, label.color.g, label.color.b, label.color.a = red, green, blue, 1.0
        label.text = f"{marker.get('role', 'marker')} #{marker['marker_id']}"

        array.markers.append(body)
        array.markers.append(label)
    return array


class CloudPublisher(Node):
    def __init__(
        self,
        ply_path: Path,
        topic: str,
        label: str = "all map IDs",
        markers: Optional[Sequence[dict]] = None,
    ) -> None:
        super().__init__(f"slam_experiment_db_cloud_{os.getpid()}")
        count, data = load_ply(ply_path)
        self.publisher = self.create_publisher(PointCloud2, topic, 1)
        self.message = PointCloud2(
            header=Header(frame_id="map"),
            height=1,
            width=count,
            fields=[
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name="rgb", offset=12, datatype=PointField.UINT32, count=1),
            ],
            is_bigendian=False,
            point_step=16,
            row_step=16 * count,
            data=data,
            is_dense=False,
        )
        self.marker_publisher = None
        self.marker_message = None
        if markers:
            from visualization_msgs.msg import MarkerArray

            self.marker_publisher = self.create_publisher(
                MarkerArray, marker_topic(topic), 1
            )
            self.marker_message = marker_array_message(markers)
        self.create_timer(1.0, self.publish_cloud)
        self.get_logger().info(
            f"Publishing {count} points from {label} on {topic}"
            + (
                f" with {len(markers)} ArUco marker(s) on {marker_topic(topic)}"
                if markers
                else ""
            )
        )

    def publish_cloud(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self.message.header.stamp = stamp
        self.publisher.publish(self.message)
        if self.marker_publisher is not None:
            for marker in self.marker_message.markers:
                marker.header.stamp = stamp
            self.marker_publisher.publish(self.marker_message)


def parse_arguments(argv: Optional[Sequence[str]] = None):
    parser = argparse.ArgumentParser()
    parser.add_argument("database", type=Path)
    parser.add_argument(
        "--optimization",
        type=int,
        choices=(0, 1, 2, 3),
        default=DEFAULT_OPTIMIZATION,
        help="rtabmap-export --opt: 0=full global, 1=iterative global, "
        "2=stored poses, 3=raw odometry. 3 ignores every loop closure the "
        "run found, which shows up as a floor that drifts apart.",
    )
    parser.add_argument("--decimation", type=int, default=4)
    parser.add_argument("--voxel", type=float, default=0.03)
    parser.add_argument("--max-range", type=float, default=5.0)
    parser.add_argument("--regenerate", action="store_true")
    parser.add_argument(
        "--horizontal-align",
        action="store_true",
        help="Split map IDs, level them independently and join boundary poses",
    )
    parser.add_argument(
        "--map-2p5d",
        action="store_true",
        help="Generate a 2.5D elevation surface from the horizontal cloud",
    )
    parser.add_argument(
        "--nav2-plan",
        action="store_true",
        help=(
            "Generate a Nav2 occupancy map and open the manual start/goal "
            "global-planning view"
        ),
    )
    parser.add_argument("--grid-resolution", type=float, default=0.05)
    parser.add_argument("--grid-min-points", type=int, default=2)
    parser.add_argument("--max-step-height", type=float, default=0.30)
    parser.add_argument("--max-roughness", type=float, default=0.50)
    parser.add_argument("--min-obstacle-cells", type=int, default=2)
    parser.add_argument(
        "--min-obstacle-height", type=float, default=MIN_OBSTACLE_HEIGHT_M,
        help="Height above the surrounding ground that makes a cell an "
        "obstacle. This is what catches a cone lying on its side.",
    )
    parser.add_argument(
        "--marker-clearance", type=float, default=MARKER_CLEARANCE_M,
        help="Radius cleared of obstacles around each confirmed marker, so a "
        "route can start at the rover and end at the survivor.",
    )
    parser.add_argument(
        "--ground-radius", type=float, default=GROUND_RADIUS_M,
        help="Radius of the disk used to estimate the ground under a cell. "
        "Must be wider than the obstacles being looked for.",
    )
    parser.add_argument("--no-rviz", action="store_true")
    parser.add_argument(
        "--topic",
        help="Cloud topic override. By default each viewer gets a private topic.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> None:
    args = parse_arguments(argv)
    database = args.database.resolve()
    if not database.is_file():
        raise FileNotFoundError(database)
    map_2p5d_requested = args.map_2p5d or args.nav2_plan
    horizontal_requested = args.horizontal_align or map_2p5d_requested

    topic = args.topic or viewer_topic(database)
    markers = None
    if horizontal_requested:
        horizontal_dir = database.parent / "horizontal_aligned_auto"
        ply_path, alignment_metadata = build_horizontal_cloud(
            database,
            horizontal_dir,
            decimation=args.decimation,
            voxel=args.voxel,
            max_range=args.max_range,
            regenerate=args.regenerate,
            optimization=args.optimization,
        )
        # Markers must ride the same per-submap transform as the points they
        # were seen against, so this can only run once alignment is done.
        overlay = build_marker_overlay(database, alignment_metadata, horizontal_dir)
        if overlay is not None:
            markers = overlay[1]["markers"]
        map_yaml = None
        if map_2p5d_requested:
            output_dir = (
                database.parent
                / "horizontal_aligned_auto"
                / output_directory_name(
                    args.grid_resolution, args.grid_min_points
                )
            )
            surface_path, _ = build_2p5d_map(
                ply_path,
                output_dir,
                resolution=args.grid_resolution,
                min_points=args.grid_min_points,
                regenerate=args.regenerate,
            )
            ply_path = surface_path
            if args.nav2_plan:
                map_yaml, _ = build_nav2_map(
                    output_dir,
                    max_step_height=args.max_step_height,
                    max_roughness=args.max_roughness,
                    min_obstacle_cells=args.min_obstacle_cells,
                    regenerate=args.regenerate,
                    min_obstacle_height=args.min_obstacle_height,
                    ground_radius=args.ground_radius,
                    markers=[
                        (position[0], position[1])
                        for marker in (markers or [])
                        if (position := marker.get("aligned_position_m"))
                    ],
                    marker_clearance=args.marker_clearance,
                )
                # RGB is more useful than elevation coloring when manually
                # choosing an ArUco target in the top-down planning view.
                ply_path = output_dir / "surface_2p5d_rgb.ply"
    else:
        output_dir = database.parent / "all_maps_export"
        output_dir.mkdir(parents=True, exist_ok=True)
        output_name = (
            f"all_maps_opt{args.optimization}_d{args.decimation}_"
            f"v{args.voxel:.3f}_r{args.max_range:.3f}".replace(".", "p")
        )
        ply_path = cloud_path(output_dir, output_name)
        if (
            args.regenerate
            or not ply_path.exists()
            or ply_path.stat().st_mtime < database.stat().st_mtime
        ):
            subprocess.run(
                export_command(
                    database,
                    output_dir,
                    output_name,
                    args.optimization,
                    args.decimation,
                    args.voxel,
                    args.max_range,
                ),
                check=True,
            )
        # Without alignment there are no submap transforms, but the markers
        # still belong on screen: place them in whichever pose space this
        # export used.
        overlay = build_direct_marker_overlay(
            database, args.optimization, output_dir
        )
        if overlay is not None:
            markers = overlay[1]["markers"]

    rclpy.init()
    if args.nav2_plan:
        label = "the RGB 2.5D reference for Nav2 planning"
    elif args.map_2p5d:
        label = "the horizontal 2.5D surface"
    else:
        label = "all map IDs"
    node = CloudPublisher(ply_path, topic, label=label, markers=markers)
    viewer_process = None
    nav2_lease = None

    def shutdown(_signum=None, _frame=None):
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    try:
        if args.nav2_plan:
            nav2_lease = Nav2SessionLease(database)
            _stop_previous_nav2_viewers()
            print(
                f"Active Nav2 map source: {database}\n"
                f"Active Nav2 YAML: {map_yaml}",
                flush=True,
            )
            viewer_process = subprocess.Popen(
                nav2_launch_command(
                    map_yaml, topic, launch_rviz=not args.no_rviz
                )
            )
        elif not args.no_rviz:
            rviz_config = (
                Path(get_package_share_directory("slam_experiment_gui"))
                / "rviz"
                / ("map_2p5d.rviz" if args.map_2p5d else "all_maps.rviz")
            )
            viewer_process = subprocess.Popen(
                rviz_command(rviz_config, topic)
            )

        if viewer_process is None:
            rclpy.spin(node)
        else:
            # The cloud publisher belongs to this RViz window. Leaving it alive
            # after RViz closes used to create multiple publishers on one shared
            # topic, making clouds from older databases flicker in new viewers.
            while rclpy.ok() and viewer_process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if viewer_process is not None and viewer_process.poll() is None:
            viewer_process.terminate()
        if nav2_lease is not None:
            nav2_lease.close()


if __name__ == "__main__":
    main(sys.argv[1:])
