"""Drive the detector with a synthetic marker, camera_info and odometry.

Exercises the whole path with no drone: render an ArUco marker at a known size
and range, publish it with matching intrinsics and a stationary odometry pose,
and check what the detector records.

    ros2 launch uav_slam robot_state_publisher.launch.py    # the camera mount
    ros2 run uav_aruco aruco_detector_node --ros-args \
        -p use_depth:=false -p marker_log_path:=/tmp/m.jsonl
    python3 src/uav_aruco/tools/synthetic_marker_feed.py

The marker sits RANGE_M straight down the optical axis, so the recorded odom
position must be the base_link -> color optical offset with RANGE_M subtracted
from z: (+0.021, +0.033, -0.101 - RANGE_M).

This is what caught the transform chain being composed one link short -- the
detector recorded (+0.021, +0.033, -0.101), the camera's own position, with the
measured range missing entirely. The unit tests did not: they restated the
arithmetic instead of calling it.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

WIDTH, HEIGHT = 640, 480
FOCAL_PX = 500.0
MARKER_M = 0.181
RANGE_M = 1.05
RATE_HZ = 15.0
OPTICAL_FRAME = "uav_realsense_color_optical_frame"


def render_marker(marker_id=1):
    """A marker of the right pixel size to sit at RANGE_M from the camera."""
    aruco = cv2.aruco
    if hasattr(aruco, "ArucoDetector"):  # OpenCV >= 4.7
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    else:
        dictionary = aruco.Dictionary_get(aruco.DICT_4X4_50)
    draw = getattr(aruco, "generateImageMarker", None) or aruco.drawMarker
    side = int(FOCAL_PX * MARKER_M / RANGE_M)
    tile = cv2.cvtColor(draw(dictionary, marker_id, side), cv2.COLOR_GRAY2BGR)
    frame = np.full((HEIGHT, WIDTH, 3), 200, np.uint8)
    top, left = (HEIGHT - side) // 2, (WIDTH - side) // 2
    frame[top:top + side, left:left + side] = tile
    return frame


class SyntheticMarkerFeed(Node):
    def __init__(self):
        super().__init__("synthetic_marker_feed")
        qos = QoSProfile(depth=5)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.image_publisher = self.create_publisher(
            Image, "/main/uav/camera/color/image_raw", qos
        )
        self.info_publisher = self.create_publisher(
            CameraInfo, "/main/uav/camera/color/camera_info", qos
        )
        self.odom_publisher = self.create_publisher(Odometry, "/vo/odom", qos)
        self.bridge = CvBridge()
        self.frame = render_marker()
        self.create_timer(1.0 / RATE_HZ, self.publish_once)
        self.get_logger().info(
            f"Marker at {RANGE_M:.2f} m; expect the detector to record "
            f"(+0.021, +0.033, {-0.1006 - RANGE_M:+.3f})"
        )

    def publish_once(self):
        stamp = self.get_clock().now().to_msg()

        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = OPTICAL_FRAME
        info.width, info.height = WIDTH, HEIGHT
        info.k = [
            FOCAL_PX, 0.0, WIDTH / 2.0,
            0.0, FOCAL_PX, HEIGHT / 2.0,
            0.0, 0.0, 1.0,
        ]
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.info_publisher.publish(info)

        # Stationary, so a fixed marker really is fixed in the odometry frame
        # and any scatter in the result is the pipeline's, not the motion's.
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.orientation.w = 1.0
        odom.pose.covariance[0] = 0.001
        self.odom_publisher.publish(odom)

        image = self.bridge.cv2_to_imgmsg(self.frame, encoding="bgr8")
        image.header.stamp = stamp
        image.header.frame_id = OPTICAL_FRAME
        self.image_publisher.publish(image)


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticMarkerFeed()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
