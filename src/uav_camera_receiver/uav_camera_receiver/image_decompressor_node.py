from copy import deepcopy

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


# A frame reordered by Wi-Fi/DDS arrives a frame or two late, so a small
# backwards step is stale data to drop. A jump this far back is a restarted
# source clock instead, and holding the old stamp against it would mute the
# node for as long as it runs.
DEFAULT_STREAM_RESTART_GAP_S = 1.0

ACCEPT = "accept"
DROP = "drop"
RESTART = "restart"


def _frame_decision(last_stamp_ns, stamp_ns, restart_gap_ns):
    """What to do with a frame given the newest stamp published so far."""
    if last_stamp_ns is None or stamp_ns > last_stamp_ns:
        return ACCEPT
    if last_stamp_ns - stamp_ns >= restart_gap_ns:
        return RESTART
    return DROP


def _camera_info_at_image_stamp(camera_info, image_header):
    info = deepcopy(camera_info)
    info.header.stamp.sec = image_header.stamp.sec
    info.header.stamp.nanosec = image_header.stamp.nanosec
    return info


def _compressed_image_qos():
    """Match the UAV CompressedImage publishers exactly."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=2,
        reliability=ReliabilityPolicy.BEST_EFFORT,
    )


def _raw_image_qos(queue_depth=2):
    """Keep local raw images compatible with RELIABLE SLAM subscribers."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(queue_depth)),
        reliability=ReliabilityPolicy.RELIABLE,
    )


def _camera_info_qos(queue_depth=2):
    """Keep UAV CameraInfo input and local output RELIABLE."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(queue_depth)),
        reliability=ReliabilityPolicy.RELIABLE,
    )


class ImageDecompressorNode(Node):
    def __init__(self):
        super().__init__("image_decompressor_node")

        self.declare_parameter("input_topic", "/uav/camera/color/image_raw/compressed")
        self.declare_parameter("output_topic", "/main/uav/camera/color/image_raw")
        self.declare_parameter("encoding", "bgr8")  # depth는 "16UC1"
        self.declare_parameter("queue_depth", 2)
        self.declare_parameter("camera_info_input_topic", "")
        self.declare_parameter("camera_info_output_topic", "")
        self.declare_parameter(
            "stream_restart_gap_s", DEFAULT_STREAM_RESTART_GAP_S
        )

        self.encoding = self.get_parameter("encoding").value
        self.bridge = CvBridge()
        self._last_stamp_ns = None
        self._camera_info = None
        self.restart_gap_ns = int(
            max(0.0, float(self.get_parameter("stream_restart_gap_s").value)) * 1e9
        )

        queue_depth = max(1, int(self.get_parameter("queue_depth").value))
        image_qos = _compressed_image_qos()
        raw_qos = _raw_image_qos(queue_depth)
        self.publisher = self.create_publisher(
            Image, self.get_parameter("output_topic").value, raw_qos
        )
        self.create_subscription(
            CompressedImage,
            self.get_parameter("input_topic").value,
            self._on_compressed,
            image_qos,
        )

        info_input = self.get_parameter("camera_info_input_topic").value
        info_output = self.get_parameter("camera_info_output_topic").value
        self.camera_info_publisher = None
        if info_input and info_output:
            camera_info_qos = _camera_info_qos(queue_depth)
            self.camera_info_publisher = self.create_publisher(
                CameraInfo, info_output, camera_info_qos
            )
            self.create_subscription(
                CameraInfo,
                info_input,
                self._on_camera_info,
                camera_info_qos,
            )
            self.get_logger().info(
                "Republishing CameraInfo with image stamps: %s -> %s"
                % (info_input, info_output)
            )
        elif info_input or info_output:
            raise ValueError(
                "camera_info_input_topic and camera_info_output_topic "
                "must be configured together"
            )

    def _on_camera_info(self, msg):
        self._camera_info = msg

    def _on_compressed(self, msg):
        # Wi-Fi/DDS may deliver an older frame after a newer one. Passing those
        # frames through makes RTAB-Map's approximate synchronizer compare
        # non-consecutive RGB/depth images and can prevent VO initialization.
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        decision = _frame_decision(
            self._last_stamp_ns, stamp_ns, self.restart_gap_ns
        )
        if decision == DROP:
            self.get_logger().warning(
                "Dropping duplicate/out-of-order frame: stamp=%d, last=%d"
                % (stamp_ns, self._last_stamp_ns),
                throttle_duration_sec=2.0,
            )
            return
        if decision == RESTART:
            self.get_logger().warning(
                "Source stream restarted: stamp jumped back %.1f s. Following "
                "the new clock." % ((self._last_stamp_ns - stamp_ns) / 1e9)
            )
            self._last_stamp_ns = None

        flag = cv2.IMREAD_UNCHANGED if self.encoding == "16UC1" else cv2.IMREAD_COLOR
        decoded = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
        if decoded is None:
            self.get_logger().warning(
                "Failed to decode compressed frame", throttle_duration_sec=2.0
            )
            return

        image = self.bridge.cv2_to_imgmsg(decoded, encoding=self.encoding)
        image.header = msg.header
        self.publisher.publish(image)

        if self.camera_info_publisher is not None:
            if self._camera_info is None:
                self.get_logger().warning(
                    "Waiting for source CameraInfo; raw image was published "
                    "without local CameraInfo",
                    throttle_duration_sec=5.0,
                )
            else:
                info = _camera_info_at_image_stamp(self._camera_info, msg.header)
                self.camera_info_publisher.publish(info)

        self._last_stamp_ns = stamp_ns


def main(args=None):
    rclpy.init(args=args)
    node = ImageDecompressorNode()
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
