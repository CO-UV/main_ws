import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image


class ImageDecompressorNode(Node):
    def __init__(self):
        super().__init__("image_decompressor_node")

        self.declare_parameter("input_topic", "/uav/camera/color/image_raw/compressed")
        self.declare_parameter("output_topic", "/main/uav/camera/color/image_raw")
        self.declare_parameter("encoding", "bgr8")  # depth는 "16UC1"
        # RELIABLE by default: depth_image_proc/RegisterNode and RTAB-Map
        # subscribe RELIABLE, and a best_effort publisher would be dropped
        # (incompatible QoS). A reliable publisher serves both reliable and
        # best_effort subscribers. Set "best_effort" to revert.
        self.declare_parameter("reliability", "reliable")

        self.encoding = self.get_parameter("encoding").value
        self.bridge = CvBridge()
        self._last_stamp_ns = None

        reliability = self.get_parameter("reliability").value
        qos = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            reliability=(
                ReliabilityPolicy.BEST_EFFORT
                if reliability == "best_effort"
                else ReliabilityPolicy.RELIABLE
            ),
        )
        self.publisher = self.create_publisher(
            Image, self.get_parameter("output_topic").value, qos
        )
        self.create_subscription(
            CompressedImage, self.get_parameter("input_topic").value, self._on_compressed, 10
        )

    def _on_compressed(self, msg):
        # Wi-Fi/DDS may deliver an older frame after a newer one. Passing those
        # frames through makes RTAB-Map's approximate synchronizer compare
        # non-consecutive RGB/depth images and can prevent VO initialization.
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self._last_stamp_ns is not None and stamp_ns <= self._last_stamp_ns:
            self.get_logger().warning(
                "Dropping duplicate/out-of-order frame: stamp=%d, last=%d"
                % (stamp_ns, self._last_stamp_ns),
                throttle_duration_sec=2.0,
            )
            return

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
