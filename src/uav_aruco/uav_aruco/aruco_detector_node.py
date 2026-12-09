"""ArUco marker detection that feeds confirmed markers into the SLAM map.

Runs alongside the camera-only SLAM pipeline as an independent node: it only
subscribes to what the pipeline already publishes and never touches the TF
tree, so it cannot perturb odometry or RTAB-Map.

Per frame it detects markers and estimates range two independent ways, drawing
both onto a debug image:

  * PnP range  -- solvePnP(IPPE_SQUARE) with the color CameraInfo and the
    physical marker_length -> the marker's full 6-DoF pose in the color
    optical frame, drawn as an RGB axis on the marker.
  * depth  -- median of the registered depth image sampled in a small window
    at the marker centre. Independent of marker_length, so it is a sanity
    check on the PnP range.

A single sighting is never recorded. Each sighting is transformed into the
odometry frame and fed to a tracker that only accepts a marker once it has been
seen continuously for `hold_seconds` (3 s by default). Confirmed markers are
appended to `marker_log_path` for the post-processing step that places them on
the finished map.

Why the odometry frame is the stored one: RTAB-Map's cloud export uses raw
odometry poses, so a marker in the odom frame lives in the same space as the
exported submap and survives horizontal alignment by that submap's own
transform. The graph-optimized map-frame pose is stored alongside it, but only
for reference -- see marker_log.py.

That pose is read from the odometry *topic*, the same source RTAB-Map writes
into Node.pose, and not from TF -- see odom_source.py for why the two are not
interchangeable.

Outputs:
  /main/aruco/debug_image   sensor_msgs/Image (bgr8) -- annotated view
  /main/aruco/poses         geometry_msgs/PoseArray  -- per-frame raw poses in
                            the color optical frame (empty without CameraInfo)
  /main/aruco/markers       visualization_msgs/MarkerArray -- confirmed
                            markers only, in the map frame
"""
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from . import geometry, marker_log
from .confirmation import ConfirmationTracker, Sighting
from .odom_source import PoseHistory
from .detection import (
    OpenCvArucoDetector,
    touches_border,
    is_allowed,
    object_points,
    parse_allowed_ids,
    parse_marker_roles,
    solve_marker_pose,
)

# BGR colours by range band (near -> far).
_COLOR_NEAR = (80, 220, 80)      # green
_COLOR_MID = (60, 210, 235)      # yellow
_COLOR_FAR = (70, 120, 240)      # orange/red
_COLOR_NOPOSE = (200, 200, 200)  # grey: detected but no metric range
_COLOR_CONFIRMED = (255, 160, 60)  # blue-ish: already confirmed

# RViz colours by role.
_ROLE_COLORS = {
    "ugv": ColorRGBA(r=0.20, g=0.60, b=1.00, a=0.90),
    "survivor": ColorRGBA(r=1.00, g=0.25, b=0.25, a=0.90),
}
_ROLE_COLOR_DEFAULT = ColorRGBA(r=0.85, g=0.85, b=0.20, a=0.90)

_MAX_PENDING = 600


#: Variance rtabmap stamps on the first pose after odometry restarts. RTAB-Map
#: itself keys its "Increment map id!" on this, so matching it means the marker
#: log and the map agree on where one odometry space ends and the next begins.
_ODOM_RESET_VARIANCE = 9999.0


def _is_usable_odom(position, orientation) -> bool:
    """Reject the all-zero pose visual odometry publishes when it is lost."""
    values = np.asarray(tuple(position) + tuple(orientation), dtype=np.float64)
    if not np.all(np.isfinite(values)):
        return False
    return float(np.linalg.norm(np.asarray(orientation, dtype=np.float64))) > 1e-9


def _is_odom_restart(covariance) -> bool:
    """Whether this pose is the first one of a new odometry space."""
    try:
        variance = float(covariance[0])
    except (IndexError, TypeError, ValueError):
        return False
    return bool(np.isfinite(variance) and variance >= _ODOM_RESET_VARIANCE)


class _Pending:
    """A sighting waiting for the TF that turns it into an odom-frame pose."""

    __slots__ = ("marker_id", "stamp", "time", "frame_id", "position",
                 "orientation", "pnp_range_m", "depth_range_m")

    def __init__(self, marker_id, stamp, time, frame_id, position, orientation,
                 pnp_range_m, depth_range_m):
        self.marker_id = marker_id
        self.stamp = stamp
        self.time = time
        self.frame_id = frame_id
        self.position = position
        self.orientation = orientation
        self.pnp_range_m = pnp_range_m
        self.depth_range_m = depth_range_m


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__("aruco_detector_node")

        self.declare_parameter("image_topic", "/main/uav/camera/color/image_raw")
        # The locally republished CameraInfo, not the UAV's. It is stamped to
        # match each decompressed image and is RELIABLE, whereas the UAV's own
        # topic may be BEST_EFFORT.
        self.declare_parameter(
            "camera_info_topic", "/main/uav/camera/color/camera_info"
        )
        self.declare_parameter(
            "depth_topic", "/main/uav/camera/depth_registered/image_rect"
        )
        self.declare_parameter("use_depth", True)
        self.declare_parameter("dictionary", "DICT_4X4_50")
        # Physical side length of the marker's OUTER black border, in metres.
        # Measured on the printed marker: 18.1 cm. A wrong value scales the PnP
        # range by exactly that ratio.
        self.declare_parameter("marker_length", 0.181)
        # Whitelist of marker IDs to keep, comma-separated string. "-1"
        # (default) or empty = keep all. e.g. "1" or "1,2,5".
        self.declare_parameter("allowed_ids", "-1")
        # Mission roles: the UGV carries one marker, the survivor the other.
        self.declare_parameter("marker_roles", "1:ugv,2:survivor")
        # Range colour bands (metres).
        self.declare_parameter("near_m", 1.0)
        self.declare_parameter("far_m", 3.0)
        self.declare_parameter("debug_image_topic", "/main/aruco/debug_image")
        self.declare_parameter("poses_topic", "/main/aruco/poses")
        self.declare_parameter("markers_topic", "/main/aruco/markers")

        # Frames. reference_frame must be the frame RTAB-Map's Node.pose lives
        # in (odom), because that is what the cloud export and the horizontal
        # alignment operate on.
        self.declare_parameter("reference_frame", "odom")
        self.declare_parameter("map_frame", "map")

        # Where the reference-frame pose comes from. "topic" reads the same
        # odometry messages RTAB-Map records as Node.pose; "tf" reverts to the
        # transform lookup, which any other publisher of a base_link transform
        # can silently take over. See odom_source.py.
        self.declare_parameter("odom_topic", "/vo/odom")
        self.declare_parameter("odom_source", "topic")
        self.declare_parameter("odom_child_frame", "base_link")
        # Odometry runs near 11 Hz here and drops the odd frame, so this has to
        # span a two-frame drop (~0.27 s) or sightings across one are lost. At
        # the speeds flown that is a few centimetres of interpolation error,
        # well inside max_position_spread_m.
        self.declare_parameter("max_odom_gap_seconds", 0.3)
        # Seconds after an odometry restart during which TF and the topic are
        # allowed to disagree while both catch up.
        self.declare_parameter("cross_check_settle_seconds", 1.0)
        # Report when the topic pose and the TF pose disagree by more than this
        # (metres); 0 disables. A non-zero report means something else is
        # publishing a transform for the odometry child frame.
        self.declare_parameter("tf_cross_check_m", 0.05)
        # A confirmation whose samples scatter more than this is not a marker
        # position, it is noise, so it is refused rather than written to the
        # log. 0 disables the check.
        self.declare_parameter("max_position_spread_m", 0.20)

        # Confirmation policy. Zero hold with one sample records a marker the
        # moment it is read. Raise both to require it to stay in view first.
        self.declare_parameter("hold_seconds", 0.0)
        self.declare_parameter("max_gap_seconds", 0.5)
        self.declare_parameter("min_samples", 1)
        self.declare_parameter("tf_timeout_seconds", 1.0)

        # Where confirmed markers are appended. Empty disables persistence.
        self.declare_parameter("marker_log_path", "")
        # How often to state what the detector is seeing. Without it a run that
        # confirms nothing leaves no record of whether a marker was ever in
        # view, which is not something the log should leave you guessing at.
        self.declare_parameter("status_period_seconds", 5.0)

        self.bridge = CvBridge()
        self.marker_length = float(self.get_parameter("marker_length").value)
        self.use_depth = bool(self.get_parameter("use_depth").value)
        self.near_m = float(self.get_parameter("near_m").value)
        self.far_m = float(self.get_parameter("far_m").value)
        self.allowed_ids = parse_allowed_ids(self.get_parameter("allowed_ids").value)
        self.roles = parse_marker_roles(self.get_parameter("marker_roles").value)
        self.reference_frame = str(self.get_parameter("reference_frame").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.tf_timeout = float(self.get_parameter("tf_timeout_seconds").value)
        self.odom_from_topic = (
            str(self.get_parameter("odom_source").value).strip().lower() == "topic"
        )
        self.odom_child_frame = str(self.get_parameter("odom_child_frame").value)
        self.max_odom_gap = float(self.get_parameter("max_odom_gap_seconds").value)
        self.cross_check_m = float(self.get_parameter("tf_cross_check_m").value)
        self.cross_check_settle = float(
            self.get_parameter("cross_check_settle_seconds").value
        )
        self.max_spread_m = float(self.get_parameter("max_position_spread_m").value)

        log_path = str(self.get_parameter("marker_log_path").value).strip()
        self.marker_log_path = Path(log_path).expanduser() if log_path else None

        self.K = None
        self.dist = None
        self.latest_depth = None
        self.latest_image_stamp = None
        self._pending = []
        self._confirmed = []
        #: Markers already reported as unpublishable, so the warning is not
        #: repeated every second by the publish timer.
        self._hidden_reported = []
        self._dropped_for_tf = 0
        self._rejected_for_spread = 0
        self.odom_history = PoseHistory()
        self._odom_frames_checked = False
        self._odom_lost = False
        self._odom_outages = 0
        self._odom_restarts = 0
        self._tf_disagreements = 0
        self._drop_reason = None
        self._window_frames = 0
        self._window_marker_frames = 0
        self._window_ids = {}
        self._window_rejected = 0
        self._window_clipped = 0
        self._odom_restarting = False
        self._odom_settled_after = 0.0

        dictionary = str(self.get_parameter("dictionary").value)
        self.detector = OpenCvArucoDetector(dictionary)
        self._objp = object_points(self.marker_length)
        self.tracker = ConfirmationTracker(
            hold_seconds=float(self.get_parameter("hold_seconds").value),
            max_gap_seconds=float(self.get_parameter("max_gap_seconds").value),
            min_samples=int(self.get_parameter("min_samples").value),
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        sensor_qos = QoSProfile(depth=5)
        sensor_qos.reliability = ReliabilityPolicy.RELIABLE
        # BEST_EFFORT accepts either a BEST_EFFORT or a RELIABLE publisher, so
        # the detector keeps working whichever CameraInfo topic it is pointed
        # at. A RELIABLE subscription silently receives nothing from the UAV's
        # BEST_EFFORT publisher.
        camera_info_qos = QoSProfile(depth=5)
        camera_info_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.debug_pub = self.create_publisher(
            Image, self.get_parameter("debug_image_topic").value, sensor_qos
        )
        self.poses_pub = self.create_publisher(
            PoseArray, self.get_parameter("poses_topic").value, sensor_qos
        )
        self.markers_pub = self.create_publisher(
            MarkerArray, self.get_parameter("markers_topic").value, 1
        )
        self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self._on_camera_info,
            camera_info_qos,
        )
        if self.use_depth:
            self.create_subscription(
                Image,
                self.get_parameter("depth_topic").value,
                self._on_depth,
                sensor_qos,
            )
        self.create_subscription(
            Image, self.get_parameter("image_topic").value, self._on_image, sensor_qos
        )
        if self.odom_from_topic:
            self.create_subscription(
                Odometry,
                self.get_parameter("odom_topic").value,
                self._on_odom,
                sensor_qos,
            )
        self.create_timer(0.05, self._resolve_pending)
        self.create_timer(1.0, self._publish_markers)
        self.status_period = float(self.get_parameter("status_period_seconds").value)
        if self.status_period > 0.0:
            self.create_timer(self.status_period, self._report_status)

        allow = "all" if -1 in self.allowed_ids else sorted(self.allowed_ids)
        self.get_logger().info(
            f"aruco_detector: detector={self.detector.name} "
            f"marker_length={self.marker_length:.3f}m allowed_ids={allow} "
            f"roles={self.roles} use_depth={self.use_depth}"
        )
        if self.tracker.hold_seconds <= 0.0 and self.tracker.min_samples <= 1:
            self.get_logger().info(
                f"Recording a marker as soon as it is read -- no hold. A "
                f"single misread will be recorded too; set allowed_ids to the "
                f"markers actually flown. Storing poses in "
                f"'{self.reference_frame}'"
            )
        else:
            self.get_logger().info(
                f"Confirming after {self.tracker.hold_seconds:.1f}s continuous "
                f"detection (max gap {self.tracker.max_gap_seconds:.2f}s, at "
                f"least {self.tracker.min_samples} samples); storing poses in "
                f"'{self.reference_frame}'"
            )
        if self.odom_from_topic:
            self.get_logger().info(
                f"Anchoring markers on {self.get_parameter('odom_topic').value} "
                f"(the pose RTAB-Map records), not on TF"
            )
        else:
            self.get_logger().warning(
                f"odom_source=tf: the '{self.reference_frame}' pose comes from a "
                f"transform lookup. Any other node publishing a transform for "
                f"'{self.odom_child_frame}' will silently displace every marker."
            )
        if self.marker_log_path is None:
            self.get_logger().warning(
                "marker_log_path is empty: confirmed markers will be reported "
                "but not saved, so they cannot be placed on the finished map"
            )
        else:
            self.get_logger().info(
                f"Confirmed markers append to {self.marker_log_path}"
            )
        self.get_logger().warning(
            "marker_length is the OUTER black-border side in metres -- measure "
            "the printed marker and set it, or the PnP range will be wrong."
        )

    def role_for(self, marker_id: int) -> str:
        return self.roles.get(int(marker_id), "unknown")

    # -- subscriptions ------------------------------------------------------
    def _on_camera_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(msg.d, dtype=np.float64)

    def _on_depth(self, msg):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"depth convert failed: {exc}", throttle_duration_sec=5.0
            )
            return
        # 16UC1 = millimetres (RealSense), 32FC1 = metres.
        self.latest_depth = (depth, depth.dtype == np.uint16)

    def _on_odom(self, msg):
        if not self._odom_frames_checked:
            self._odom_frames_checked = True
            self._check_odom_frames(msg)

        orientation = (
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        position = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )
        # Visual odometry runs with publish_null_when_lost, so a frame it could
        # not solve arrives as an all-zero pose rather than not at all. That is
        # not a pose, but it is also not the end of the odometry space: the
        # usual case is a hiccup of one or two frames that recovers exactly
        # where it left off. Skip the sample and let the gap speak for itself --
        # sightings inside it find no pose and are dropped, and an outage longer
        # than the tracker's max_gap breaks the run on its own.
        if not _is_usable_odom(position, orientation):
            self._on_odom_lost()
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # A restart is the different thing. The poses that follow are in a new
        # space, so nothing measured in the old one may be carried across it.
        # Only the transition counts: the restart variance can be stamped on
        # more than one pose, and acting on each would clear a history that has
        # already been rebuilt in the new space.
        restarting = _is_odom_restart(msg.pose.covariance)
        if restarting and not self._odom_restarting:
            self._on_odom_restart(stamp)
        self._odom_restarting = restarting

        self._odom_lost = False
        self.odom_history.add(stamp, position, orientation)

    def _on_odom_lost(self):
        if self._odom_lost:
            return
        self._odom_lost = True
        self._odom_outages += 1
        self.get_logger().warning(
            f"Visual odometry could not solve this frame "
            f"({self._odom_outages} outages so far). Sightings during the gap "
            f"cannot be placed; a gap over "
            f"{self.tracker.max_gap_seconds:.2f}s also restarts the hold.",
            throttle_duration_sec=5.0,
        )

    def _on_odom_restart(self, stamp):
        self._odom_restarts += 1
        self._odom_settled_after = stamp + self.cross_check_settle
        self.odom_history.clear()
        interrupted = self.tracker.reset()
        self._pending.clear()
        detail = f", interrupting marker {interrupted}" if interrupted else ""
        self.get_logger().warning(
            f"Visual odometry restarted ({self._odom_restarts} so far)"
            f"{detail}. Everything measured before this is in the previous "
            f"odometry space and is not carried across."
        )

    def _check_odom_frames(self, msg):
        """Fail loudly on a mismatch instead of storing markers in a frame that
        is not the one the map is built in."""
        if msg.header.frame_id and msg.header.frame_id != self.reference_frame:
            self.get_logger().error(
                f"Odometry is published in '{msg.header.frame_id}' but markers "
                f"are stored in '{self.reference_frame}'. Set reference_frame to "
                f"match, or the markers will not line up with the exported map."
            )
        if msg.child_frame_id and msg.child_frame_id != self.odom_child_frame:
            self.get_logger().warning(
                f"Odometry tracks '{msg.child_frame_id}', not the configured "
                f"odom_child_frame '{self.odom_child_frame}'; using the former."
            )
            self.odom_child_frame = msg.child_frame_id

    def _on_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"image convert failed: {exc}", throttle_duration_sec=5.0
            )
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.latest_image_stamp = stamp

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        observations, rejected = self.detector.detect(gray)
        height, width = gray.shape[:2]
        clipped = sum(
            1 for candidate in rejected if touches_border(candidate, width, height)
        )
        self._window_rejected += len(rejected)
        self._window_clipped += clipped

        poses = PoseArray()
        poses.header = msg.header

        n_drawn = 0
        for observation in observations:
            if not is_allowed(observation.marker_id, self.allowed_ids):
                continue
            self._handle_observation(frame, observation, msg, stamp, poses)
            n_drawn += 1
            self._window_ids[observation.marker_id] = (
                self._window_ids.get(observation.marker_id, 0) + 1
            )

        self._window_frames += 1
        if n_drawn:
            self._window_marker_frames += 1

        self._draw_hud(frame, n_drawn, len(rejected), clipped)

        self.poses_pub.publish(poses)
        debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)

    # -- per-marker handling -----------------------------------------------
    def _handle_observation(self, frame, observation, msg, stamp, poses):
        pts = observation.corners
        center = observation.center
        cx, cy = int(round(center[0])), int(round(center[1]))

        depth_range = self._sample_depth(cx, cy)
        pnp_xyz = None
        pnp_range = None
        if self.K is not None:
            solved = solve_marker_pose(pts, self._objp, self.K, self.dist)
            if solved is not None:
                position, quaternion, rvec = solved
                pnp_xyz = tuple(float(value) for value in position)
                pnp_range = float(np.linalg.norm(position))
                cv2.drawFrameAxes(
                    frame,
                    self.K,
                    self.dist,
                    rvec,
                    position.reshape(3, 1),
                    self.marker_length * 0.5,
                    2,
                )
                # Keep publishing the raw per-frame pose stream unchanged.
                poses.poses.append(self._pose_message(position, quaternion))
                self._queue_sighting(
                    observation.marker_id,
                    stamp,
                    msg.header,
                    position,
                    quaternion,
                    pnp_range,
                    depth_range,
                )

        range_m = pnp_range if pnp_range is not None else depth_range
        progress = self.tracker.progress().get(observation.marker_id)
        confirmed = bool(progress and progress[2])
        color = _COLOR_CONFIRMED if confirmed else self._range_color(range_m)

        cv2.polylines(frame, [pts.astype(np.int32)], True, color, 2, cv2.LINE_AA)
        cv2.circle(frame, (cx, cy), 4, color, -1, cv2.LINE_AA)

        role = self.role_for(observation.marker_id)
        lines = [f"ID {observation.marker_id} [{role}]"]
        if pnp_xyz is not None:
            x, y, z = pnp_xyz
            lines.append(f"x{x:+.2f} y{y:+.2f} z{z:+.2f} m")
            lines.append(f"range {pnp_range:.2f} m")
        if depth_range is not None:
            lines.append(f"depth(z) {depth_range:.2f} m")
        if len(lines) == 1:
            lines.append("no range")
        if confirmed:
            lines.append("CONFIRMED")
        elif progress is not None:
            lines.append(
                f"hold {progress[0]:.1f}/{self.tracker.hold_seconds:.1f}s "
                f"({progress[1]} frames)"
            )
        self._draw_label(frame, pts, lines, color)

    def _queue_sighting(
        self, marker_id, stamp, header, position, quaternion, pnp_range, depth_range
    ):
        """Hold the sighting until the odometry TF for its stamp is available.

        Resolving TF inside this callback with a timeout would block the
        executor that feeds the TF buffer, so the lookup is retried from a
        timer instead.
        """
        self._pending.append(
            _Pending(
                marker_id=marker_id,
                stamp=stamp,
                time=Time.from_msg(header.stamp),
                frame_id=header.frame_id,
                position=position,
                orientation=quaternion,
                pnp_range_m=pnp_range,
                depth_range_m=depth_range,
            )
        )
        if len(self._pending) > _MAX_PENDING:
            del self._pending[: len(self._pending) - _MAX_PENDING]

    # -- TF resolution and confirmation ------------------------------------
    def _lookup(self, target_frame, source_frame, time):
        """Non-blocking TF lookup; returns (translation, quaternion) or None."""
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame, source_frame, time
            )
        except Exception:  # noqa: BLE001 -- tf2 raises several unrelated types
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return (
            np.array([translation.x, translation.y, translation.z]),
            np.array([rotation.x, rotation.y, rotation.z, rotation.w]),
        )

    def _camera_pose(self, item):
        """Pose of the sighting's camera frame in the reference frame.

        Built from two independent pieces, because only one of them is safe to
        take from TF: the camera's mounting on the body (static, owned by
        robot_state_publisher) is a transform lookup, while the body's odometry
        pose comes from the odometry topic RTAB-Map itself records. Returns
        Returns (pose, None) or (None, reason) -- naming which of the two
        pieces was missing, because they fail for entirely different reasons
        and a message blaming the wrong one sends you looking in the wrong
        place.
        """
        mount = self._lookup(self.odom_child_frame, item.frame_id, item.time)
        if mount is None:
            return None, (
                f"no {self.odom_child_frame} -> {item.frame_id} transform "
                f"(is robot_state_publisher running, and does the image's "
                f"frame_id exist in the URDF?)"
            )
        if self.odom_from_topic:
            base = self.odom_history.pose_at(item.stamp, self.max_odom_gap)
            if base is None:
                return None, (
                    f"no pose on '{self.get_parameter('odom_topic').value}' "
                    f"covering this stamp"
                )
            self._cross_check_odom(item, base)
        else:
            base = self._lookup(
                self.reference_frame, self.odom_child_frame, item.time
            )
            if base is None:
                return None, (
                    f"no {self.reference_frame} -> {self.odom_child_frame} "
                    f"transform"
                )
        return geometry.chain(base, mount), None

    def _latest_tf_stamp(self):
        """Stamp of the newest reference->child transform, or None."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.reference_frame, self.odom_child_frame, Time()
            )
        except Exception:  # noqa: BLE001 -- tf2 raises several unrelated types
            return None
        stamp = transform.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    def _cross_check_odom(self, item, base):
        """Report a TF tree that disagrees with the odometry topic.

        They should describe the same pose. A lasting disagreement means the
        two have come apart -- another publisher owning the odometry child
        frame, or a transform stream that has stopped advancing -- which is the
        failure that put markers near the odometry origin instead of under the
        camera. A brief one around a restart is just the two catching up, so
        the window after a restart is not checked.
        """
        if self.cross_check_m <= 0.0 or item.stamp < self._odom_settled_after:
            return
        from_tf = self._lookup(
            self.reference_frame, self.odom_child_frame, item.time
        )
        if from_tf is None:
            return
        error = float(np.linalg.norm(from_tf[0] - base[0]))
        if error <= self.cross_check_m:
            return

        # Say which of the two it is rather than naming one cause. Date the TF
        # value against the poses actually held: a transform stream that trails
        # the topic reports a pose the robot really was at, just seconds ago.
        # Comparing against the newest transform in the buffer is not enough --
        # the newest can be current while the entries around this stamp are
        # sparse, and the interpolation between them lands in the past.
        matched = self.odom_history.closest_to(from_tf[0])
        if matched is not None and matched[1] < error * 0.5:
            reason = (
                f"that is where the robot was {item.stamp - matched[0]:.2f}s "
                f"earlier (matched to {matched[1]:.2f} m), so the transform "
                f"stream is behind the topic rather than contradicting it"
            )
        else:
            reason = (
                f"that matches no pose the robot has held, so something "
                f"besides visual odometry may be publishing a transform for "
                f"'{self.odom_child_frame}' -- check `ros2 node list`"
            )
        self.get_logger().error(
            f"TF disagrees with the odometry topic by {error:.2f} m for "
            f"{self.reference_frame} -> {self.odom_child_frame} at "
            f"t={item.stamp:.3f}: topic says "
            f"({base[0][0]:+.2f}, {base[0][1]:+.2f}, {base[0][2]:+.2f}), TF "
            f"says ({from_tf[0][0]:+.2f}, {from_tf[0][1]:+.2f}, "
            f"{from_tf[0][2]:+.2f}). {reason}. Markers use the topic and stay "
            f"correct; anything reading TF, RViz included, does not.",
            throttle_duration_sec=10.0,
        )

    def _resolve_pending(self):
        if not self._pending:
            return
        latest = self.latest_image_stamp
        still_pending = []
        for item in self._pending:
            resolved, reason = self._camera_pose(item)
            if resolved is None:
                if latest is not None and latest - item.stamp > self.tf_timeout:
                    self._dropped_for_tf += 1
                    self._drop_reason = reason
                    self.get_logger().warning(
                        f"Cannot place marker {item.marker_id} seen at "
                        f"t={item.stamp:.3f}: {reason}. Dropped "
                        f"{self._dropped_for_tf} sightings so far.",
                        throttle_duration_sec=5.0,
                    )
                    continue
                still_pending.append(item)
                continue

            # The camera's pose is only two thirds of the path: the sighting
            # itself is the last link, and without it the "marker" is recorded
            # wherever the camera was.
            position, orientation = geometry.chain(
                resolved, (item.position, item.orientation)
            )
            confirmation = self.tracker.add(
                Sighting(
                    marker_id=item.marker_id,
                    stamp=item.stamp,
                    position_m=position,
                    orientation_xyzw=orientation,
                    pnp_range_m=item.pnp_range_m,
                    depth_range_m=item.depth_range_m,
                )
            )
            if confirmation is not None and self._accept(confirmation):
                self._on_confirmed(confirmation, item.time)
        self._pending = still_pending
        if latest is not None:
            self.tracker.expire(latest)

    def _accept(self, confirmation) -> bool:
        """Refuse a confirmation whose own samples do not agree on a position.

        Held long enough is not the same as measured well: a run whose samples
        scatter by tens of centimetres has not located anything, and writing its
        median to the log would present that guess as a finding.
        """
        if self.max_spread_m <= 0.0:
            return True
        if confirmation.position_spread_m <= self.max_spread_m:
            return True
        self._rejected_for_spread += 1
        # Let the marker rebuild a run and try again, rather than leaving the
        # track confirmed and the marker unmeasurable for the rest of the run.
        self.tracker.drop(confirmation.marker_id)
        self.get_logger().warning(
            f"Marker {confirmation.marker_id} held for "
            f"{confirmation.held_seconds:.1f}s but its {confirmation.sample_count} "
            f"samples scatter {confirmation.position_spread_m:.2f} m (limit "
            f"{self.max_spread_m:.2f} m); not recorded. Rejected "
            f"{self._rejected_for_spread} so far -- check the odometry pose and "
            f"marker_length, or raise max_position_spread_m if this is expected."
        )
        return False

    def _on_confirmed(self, confirmation, time):
        role = self.role_for(confirmation.marker_id)
        map_position = map_orientation = None
        at_stamp = True
        resolved = self._lookup(self.map_frame, self.reference_frame, time)
        if resolved is None:
            # map -> odom is the loop-closure correction, not a pose: it moves
            # slowly and the latest one is the right answer for anything but
            # an audit. Replaying a bag has no transform at the sighting's own
            # stamp at all -- the images carry the original capture time while
            # the correction is published now -- and without this fallback the
            # marker is confirmed and logged but never published, so the live
            # display stays empty through a whole replayed mission.
            at_stamp = False
            resolved = self._lookup(self.map_frame, self.reference_frame, Time())
        if resolved is None:
            self.get_logger().warning(
                f"No {self.map_frame} -> {self.reference_frame} transform for "
                f"marker {confirmation.marker_id}, at its stamp or at all; "
                f"recording the {self.reference_frame} pose only. It will not "
                f"appear on the live display."
            )
        else:
            if not at_stamp:
                self.get_logger().info(
                    f"No {self.map_frame} -> {self.reference_frame} transform "
                    f"at marker {confirmation.marker_id}'s stamp; using the "
                    f"latest correction instead."
                )
            map_position, map_orientation = geometry.compose(
                resolved[0],
                resolved[1],
                confirmation.position_m,
                confirmation.orientation_xyzw,
            )

        record = marker_log.confirmation_record(
            confirmation,
            role=role,
            reference_frame=self.reference_frame,
            detector=self.detector.name,
            marker_length_m=self.marker_length,
            map_frame=self.map_frame,
            map_position=map_position,
            map_orientation=map_orientation,
            confirmed_at=datetime.now().isoformat(timespec="milliseconds"),
            map_pose_at_stamp=at_stamp,
        )
        self._confirmed.append(record)

        position = confirmation.position_m
        self.get_logger().info(
            f"CONFIRMED marker {confirmation.marker_id} [{role}] after "
            f"{confirmation.held_seconds:.1f}s / {confirmation.sample_count} frames: "
            f"{self.reference_frame} xyz "
            f"({position[0]:+.2f}, {position[1]:+.2f}, {position[2]:+.2f}) m, "
            f"spread {confirmation.position_spread_m:.3f} m"
        )
        if self.marker_log_path is not None:
            try:
                marker_log.append_record(self.marker_log_path, record)
            except OSError as error:
                self.get_logger().error(
                    f"Could not append to {self.marker_log_path}: {error}"
                )
        self._publish_markers()

    def _publish_markers(self):
        if not self._confirmed:
            return
        array = MarkerArray()
        hidden = []
        for index, record in enumerate(marker_log.first_per_marker(self._confirmed)):
            pose_source = record.get("map_frame")
            if pose_source is None:
                # Confirmed and logged, but with no pose in the frame this
                # topic is published in. Say so once rather than leaving the
                # mission display quietly empty.
                hidden.append(record["marker_id"])
                continue
            color = _ROLE_COLORS.get(record["role"], _ROLE_COLOR_DEFAULT)
            body = Marker()
            body.header.frame_id = self.map_frame
            body.header.stamp = self.get_clock().now().to_msg()
            body.ns = "aruco_confirmed"
            body.id = index * 2
            body.type = Marker.CUBE
            body.action = Marker.ADD
            body.pose.position.x = pose_source["position_m"][0]
            body.pose.position.y = pose_source["position_m"][1]
            body.pose.position.z = pose_source["position_m"][2]
            (
                body.pose.orientation.x,
                body.pose.orientation.y,
                body.pose.orientation.z,
                body.pose.orientation.w,
            ) = pose_source["orientation_xyzw"]
            body.scale.x = self.marker_length
            body.scale.y = self.marker_length
            body.scale.z = 0.01
            body.color = color

            label = Marker()
            label.header = body.header
            label.ns = "aruco_confirmed"
            label.id = index * 2 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = body.pose.position.x
            label.pose.position.y = body.pose.position.y
            label.pose.position.z = body.pose.position.z + 0.25
            label.pose.orientation.w = 1.0
            label.scale.z = 0.20
            label.color = color
            label.text = f"{record['role']} #{record['marker_id']}"

            array.markers.append(body)
            array.markers.append(label)
        if hidden and hidden != self._hidden_reported:
            self._hidden_reported = list(hidden)
            self.get_logger().warning(
                f"Marker(s) {sorted(hidden)} are confirmed but have no "
                f"{self.map_frame} pose, so they cannot be published on "
                f"{self.get_parameter('markers_topic').value} and will not "
                f"reach the mission display."
            )
        if array.markers:
            self.markers_pub.publish(array)

    def _report_status(self):
        """State what the detector is seeing, so silence is never ambiguous."""
        frames = self._window_frames
        seen = self._window_marker_frames
        ids = self._window_ids
        rejected = self._window_rejected
        clipped = self._window_clipped
        self._window_frames = 0
        self._window_marker_frames = 0
        self._window_ids = {}
        self._window_rejected = 0
        self._window_clipped = 0

        if frames == 0:
            self.get_logger().warning(
                f"No images in the last {self.status_period:.0f}s on "
                f"'{self.get_parameter('image_topic').value}'. Nothing can be "
                f"detected until they arrive."
            )
            return

        parts = [f"{frames} frames"]
        if seen:
            detail = ", ".join(f"id {key} x{ids[key]}" for key in sorted(ids))
            parts.append(f"marker in {seen} ({detail})")
        else:
            parts.append("no marker in any frame")
        if rejected and not seen:
            # Marker-shaped quads OpenCV could not read a code from. Only worth
            # saying when nothing was read at all, which is the case it
            # distinguishes: something was there but would not decode, versus
            # nothing marker-like in view. Alongside a successful read these
            # are mostly the marker's own inner cells. Reported as a count, not
            # a diagnosis.
            note = f"{rejected} shapes seen but not readable as a marker"
            if clipped:
                note += f" ({clipped} at the frame edge)"
            parts.append(note)

        progress = self.tracker.progress()
        if progress:
            holds = ", ".join(
                f"{marker_id} {held:.1f}/{self.tracker.hold_seconds:.1f}s "
                f"({count} samples)" + (" CONFIRMED" if done else "")
                for marker_id, (held, count, done) in sorted(progress.items())
            )
            parts.append(f"holding: {holds}")
        elif seen:
            # Seen every frame yet holding nothing means the sightings are not
            # reaching the tracker -- no intrinsics, or no odometry for them.
            parts.append("holding: nothing")

        health = []
        if self.K is None:
            health.append("NO camera_info -> no PnP, nothing can be held")
        if self.odom_from_topic and len(self.odom_history) == 0:
            health.append(
                f"NO odometry on '{self.get_parameter('odom_topic').value}'"
            )
        elif self._odom_lost:
            health.append("odometry lost")
        if self._pending:
            health.append(f"{len(self._pending)} awaiting a pose")
        if self._dropped_for_tf and self._drop_reason:
            health.append(f"dropping sightings: {self._drop_reason}")
        for label, count in (
            ("dropped so far", self._dropped_for_tf),
            ("refused as too scattered", self._rejected_for_spread),
            ("odometry restarts", self._odom_restarts),
        ):
            if count:
                health.append(f"{count} {label}")
        if health:
            parts.append(" | ".join(health))

        self.get_logger().info(f"aruco {self.status_period:.0f}s: " + "; ".join(parts))

    def _sample_depth(self, cx, cy):
        if not self.use_depth or self.latest_depth is None:
            return None
        depth, is_mm = self.latest_depth
        h, w = depth.shape[:2]
        if not (0 <= cx < w and 0 <= cy < h):
            return None
        r = 3  # +/- window
        x0, x1 = max(0, cx - r), min(w, cx + r + 1)
        y0, y1 = max(0, cy - r), min(h, cy + r + 1)
        patch = depth[y0:y1, x0:x1].astype(np.float32)
        valid = patch[patch > 0]
        if valid.size == 0:
            return None
        val = float(np.median(valid))
        return val / 1000.0 if is_mm else val

    # -- drawing helpers ----------------------------------------------------
    def _range_color(self, range_m):
        if range_m is None:
            return _COLOR_NOPOSE
        if range_m <= self.near_m:
            return _COLOR_NEAR
        if range_m <= self.far_m:
            return _COLOR_MID
        return _COLOR_FAR

    def _draw_label(self, frame, pts, lines, color):
        # Anchor above the top-left-most corner.
        x = int(pts[:, 0].min())
        y = int(pts[:, 1].min())
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale, thick, pad, lh = 0.6, 2, 4, 22
        box_w = max(cv2.getTextSize(t, font, scale, thick)[0][0] for t in lines) + 2 * pad
        box_h = lh * len(lines) + pad
        top = max(0, y - box_h - 6)
        cv2.rectangle(frame, (x, top), (x + box_w, top + box_h), (0, 0, 0), -1)
        for i, text in enumerate(lines):
            ty = top + lh * (i + 1) - 4
            cv2.putText(frame, text, (x + pad, ty), font, scale, color, thick, cv2.LINE_AA)

    def _draw_hud(self, frame, n_markers, n_rejected, n_clipped=0):
        confirmed = len(marker_log.first_per_marker(self._confirmed))
        txt = (
            f"markers: {n_markers}   rejected: {n_rejected}"
            + (f" ({n_clipped} at edge)" if n_clipped else "")
            + "   "
            f"confirmed: {confirmed}"
        )
        if self.K is None:
            txt += "   [waiting camera_info -> no PnP range]"
        if self._odom_lost:
            txt += "   [odom lost -> cannot place]"
        elif self._odom_restarts:
            txt += f"   [odom restarts x{self._odom_restarts}]"
        elif self.odom_from_topic and len(self.odom_history) == 0:
            txt += "   [waiting odom -> cannot place]"
        if self._rejected_for_spread:
            txt += f"   [too scattered x{self._rejected_for_spread}]"
        if self._pending:
            txt += f"   [pending {len(self._pending)}]"
        cv2.putText(
            frame, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
            (255, 255, 255), 2, cv2.LINE_AA,
        )

    @staticmethod
    def _pose_message(position, quaternion):
        from geometry_msgs.msg import Pose

        pose = Pose()
        pose.position.x = float(position[0])
        pose.position.y = float(position[1])
        pose.position.z = float(position[2])
        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        return pose


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
