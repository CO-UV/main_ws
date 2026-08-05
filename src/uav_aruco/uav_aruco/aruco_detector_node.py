"""
ArUco marker detector with a distance-annotated debug image.

Subscribes to the main-PC color stream (+ CameraInfo, + registered depth) and
detects ArUco markers. For every marker it estimates range two independent
ways and draws both onto a debug image:

  * PnP range  -- solvePnP(IPPE_SQUARE) with the color CameraInfo and the
    physical marker_length -> straight-line distance camera->marker (metres).
    Also gives the 3D pose, drawn as an RGB axis on the marker.
  * depth  -- median of the registered depth image sampled in a small window
    at the marker centre (metres). Independent of marker_length, so it is a
    sanity check on the PnP range (and works even before CameraInfo arrives).

Outputs:
  /main/aruco/debug_image   sensor_msgs/Image (bgr8) -- annotated view
  /main/aruco/poses         geometry_msgs/PoseArray  -- marker poses in the
                            color optical frame (empty when CameraInfo missing)

OpenCV note: written to run on both the pre-4.7 aruco API (ROS Humble ships
4.5.4) and the >=4.7 ArucoDetector API. Pose uses solvePnP + drawFrameAxes,
which exist in both, instead of the removed estimatePoseSingleMarkers.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

# BGR colours by range band (near -> far).
_COLOR_NEAR = (80, 220, 80)     # green
_COLOR_MID = (60, 210, 235)     # yellow
_COLOR_FAR = (70, 120, 240)     # orange/red
_COLOR_NOPOSE = (200, 200, 200)  # grey: detected but no metric range


class ArucoDetectorNode(Node):
    def __init__(self):
        super().__init__("aruco_detector_node")

        self.declare_parameter("image_topic", "/main/uav/camera/color/image_raw")
        self.declare_parameter("camera_info_topic", "/uav/camera/color/camera_info")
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
        # Range colour bands (metres).
        self.declare_parameter("near_m", 1.0)
        self.declare_parameter("far_m", 3.0)
        self.declare_parameter("debug_image_topic", "/main/aruco/debug_image")
        self.declare_parameter("poses_topic", "/main/aruco/poses")

        self.use_depth = self.get_parameter("use_depth").value
        self.marker_length = float(self.get_parameter("marker_length").value)
        self.allowed_ids = self._parse_ids(self.get_parameter("allowed_ids").value)
        self.near_m = float(self.get_parameter("near_m").value)
        self.far_m = float(self.get_parameter("far_m").value)

        self.bridge = CvBridge()
        self.K = None          # 3x3 intrinsics
        self.dist = None       # distortion coeffs
        self.latest_depth = None  # (np.ndarray, is_millimetres)

        dict_name = self.get_parameter("dictionary").value
        self._aruco_dict, self._detect = self._build_detector(dict_name)

        # marker-frame object points (centre origin), matching detectMarkers
        # corner order: TL, TR, BR, BL with marker x-right, y-up, z-out.
        h = self.marker_length / 2.0
        self._objp = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]],
            dtype=np.float32,
        )

        sensor_qos = QoSProfile(depth=5)
        sensor_qos.reliability = ReliabilityPolicy.RELIABLE

        self.debug_pub = self.create_publisher(
            Image, self.get_parameter("debug_image_topic").value, sensor_qos
        )
        self.poses_pub = self.create_publisher(
            PoseArray, self.get_parameter("poses_topic").value, sensor_qos
        )
        self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self._on_camera_info,
            sensor_qos,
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

        allow = "all" if -1 in self.allowed_ids else sorted(self.allowed_ids)
        self.get_logger().info(
            f"aruco_detector: dict={dict_name} marker_length={self.marker_length:.3f}m "
            f"allowed_ids={allow} use_depth={self.use_depth}"
        )
        self.get_logger().warning(
            "marker_length is the OUTER black-border side in metres -- measure "
            "the printed marker and set it, or the PnP range will be wrong."
        )

    # -- detector construction (version-adaptive) ---------------------------
    def _build_detector(self, dict_name):
        aruco = cv2.aruco
        key = getattr(aruco, dict_name, None)
        if key is None:
            self.get_logger().warning(
                f"unknown dictionary '{dict_name}', falling back to DICT_4X4_50"
            )
            key = aruco.DICT_4X4_50
        adict = aruco.getPredefinedDictionary(key)

        if hasattr(aruco, "ArucoDetector"):  # OpenCV >= 4.7
            params = aruco.DetectorParameters()
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            detector = aruco.ArucoDetector(adict, params)

            def _detect(gray):
                return detector.detectMarkers(gray)

        else:  # OpenCV <= 4.6 (Humble default: 4.5.4)
            params = aruco.DetectorParameters_create()
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX

            def _detect(gray):
                return aruco.detectMarkers(gray, adict, parameters=params)

        return adict, _detect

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

    def _on_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"image convert failed: {exc}", throttle_duration_sec=5.0
            )
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = self._detect(gray)

        poses = PoseArray()
        poses.header = msg.header

        n_drawn = 0
        if ids is not None:
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                if -1 not in self.allowed_ids and int(marker_id) not in self.allowed_ids:
                    continue
                self._annotate_marker(frame, marker_corners, int(marker_id), poses)
                n_drawn += 1

        self._draw_hud(frame, n_drawn, 0 if rejected is None else len(rejected))

        self.poses_pub.publish(poses)
        debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)

    # -- per-marker annotation ---------------------------------------------
    def _annotate_marker(self, frame, marker_corners, marker_id, poses):
        pts = marker_corners.reshape(4, 2)
        center = pts.mean(axis=0)
        cx, cy = int(round(center[0])), int(round(center[1]))

        pnp_xyz = None    # (x, y, z) of marker in the color optical frame [m]
        pnp_range = None  # straight-line distance = ||(x, y, z)|| [m]
        if self.K is not None:
            ok, rvec, tvec = cv2.solvePnP(
                self._objp,
                pts.astype(np.float32),
                self.K,
                self.dist,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if ok:
                # optical frame: x=right, y=down, z=forward (out of the lens).
                pnp_xyz = tuple(float(v) for v in tvec.flatten())
                pnp_range = float(np.linalg.norm(tvec))
                cv2.drawFrameAxes(
                    frame, self.K, self.dist, rvec, tvec, self.marker_length * 0.5, 2
                )
                poses.poses.append(self._pose_from_rtvec(rvec, tvec))

        depth_range = self._sample_depth(cx, cy)

        # Colour/label from the best available metric range (PnP preferred).
        range_m = pnp_range if pnp_range is not None else depth_range
        color = self._range_color(range_m)

        cv2.polylines(frame, [pts.astype(np.int32)], True, color, 2, cv2.LINE_AA)
        cv2.circle(frame, (cx, cy), 4, color, -1, cv2.LINE_AA)

        lines = [f"ID {marker_id}"]
        if pnp_xyz is not None:
            x, y, z = pnp_xyz
            lines.append(f"x{x:+.2f} y{y:+.2f} z{z:+.2f} m")
            lines.append(f"range {pnp_range:.2f} m")
        if depth_range is not None:
            lines.append(f"depth(z) {depth_range:.2f} m")
        if len(lines) == 1:
            lines.append("no range")
        self._draw_label(frame, pts, lines, color)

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

    def _draw_hud(self, frame, n_markers, n_rejected):
        txt = f"markers: {n_markers}   rejected: {n_rejected}"
        if self.K is None:
            txt += "   [waiting camera_info -> no PnP range]"
        cv2.putText(
            frame, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
            (255, 255, 255), 2, cv2.LINE_AA,
        )

    @staticmethod
    def _parse_ids(raw):
        # "-1"/"" -> {-1} (all); "1,2" -> {1, 2}
        ids = set()
        for tok in str(raw).replace(" ", "").split(","):
            if tok:
                try:
                    ids.add(int(tok))
                except ValueError:
                    continue
        return ids or {-1}

    @staticmethod
    def _pose_from_rtvec(rvec, tvec):
        R, _ = cv2.Rodrigues(rvec)
        pose = Pose()
        pose.position.x = float(tvec[0])
        pose.position.y = float(tvec[1])
        pose.position.z = float(tvec[2])
        # rotation matrix -> quaternion
        t = np.trace(R)
        if t > 0:
            s = np.sqrt(t + 1.0) * 2
            w = 0.25 * s
            x = (R[2, 1] - R[1, 2]) / s
            y = (R[0, 2] - R[2, 0]) / s
            z = (R[1, 0] - R[0, 1]) / s
        else:
            i = np.argmax([R[0, 0], R[1, 1], R[2, 2]])
            if i == 0:
                s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
                w = (R[2, 1] - R[1, 2]) / s
                x = 0.25 * s
                y = (R[0, 1] + R[1, 0]) / s
                z = (R[0, 2] + R[2, 0]) / s
            elif i == 1:
                s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
                w = (R[0, 2] - R[2, 0]) / s
                x = (R[0, 1] + R[1, 0]) / s
                y = 0.25 * s
                z = (R[1, 2] + R[2, 1]) / s
            else:
                s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
                w = (R[1, 0] - R[0, 1]) / s
                x = (R[0, 2] + R[2, 0]) / s
                y = (R[1, 2] + R[2, 1]) / s
                z = 0.25 * s
        pose.orientation.x = float(x)
        pose.orientation.y = float(y)
        pose.orientation.z = float(z)
        pose.orientation.w = float(w)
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
