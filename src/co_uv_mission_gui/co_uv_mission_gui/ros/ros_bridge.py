import threading
import time

from .marker_adapter import FirstDetectionFilter, marker_events
from .topic_rate_monitor import TopicRate


class RosBridge:
    """rclpy executor isolated from Qt; callbacks are delivered through hooks."""

    TOPICS = {
        "color": "/main/uav/camera/color/image_raw",
        "depth": "/main/uav/camera/depth/image_rect_raw",
        "odom": "/vo/odom",
    }

    def __init__(self, rate_callback, marker_callback, path_callback=None,
                 costmap_callback=None):
        self.rate_callback = rate_callback
        self.marker_callback = marker_callback
        self.path_callback = path_callback
        self.costmap_callback = costmap_callback
        self.rates = {key: TopicRate() for key in self.TOPICS}
        self.filter = FirstDetectionFilter()
        self._stop = threading.Event()
        self.thread = None
        self.node = None
        self._owns_context = False

    def start(self):
        import rclpy
        from nav_msgs.msg import OccupancyGrid, Odometry
        from nav_msgs.msg import Path
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from sensor_msgs.msg import Image
        from visualization_msgs.msg import MarkerArray
        from rclpy.qos import (
            DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
        )
        if not rclpy.ok():
            rclpy.init(args=[])
            self._owns_context = True
        self.node = rclpy.create_node("co_uv_mission_gui_monitor")
        # Match the proven rgbd_stamp_monitor policy. BEST_EFFORT subscribers
        # accept both BEST_EFFORT camera publishers and the local RELIABLE
        # decompressor publishers, avoiding a silent DDS QoS mismatch.
        monitor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.node.create_subscription(
            Image, self.TOPICS["color"],
            lambda _: self.rates["color"].mark(), monitor_qos)
        self.node.create_subscription(
            Image, self.TOPICS["depth"],
            lambda _: self.rates["depth"].mark(), monitor_qos)
        self.node.create_subscription(
            Odometry, self.TOPICS["odom"],
            lambda _: self.rates["odom"].mark(), monitor_qos)

        def markers(message):
            for event in marker_events(message.markers, time.time()):
                if self.filter.accept(event):
                    self.marker_callback(event)
        self.node.create_subscription(MarkerArray, "/main/aruco/markers", markers, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.initial_pose_publisher = self.node.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self.goal_publisher = self.node.create_publisher(PoseStamped, "/goal_pose", 10)
        self.mission_path_publisher = self.node.create_publisher(
            Path, "/mission/global_path", latched)
        # Latched: the requester has to still have them when a later goal
        # arrives, and it may well have started after this was published.
        self.via_points_publisher = self.node.create_publisher(
            Path, "/mission/via_points", latched)

        def path_received(message):
            if not message.poses:
                return
            self.mission_path_publisher.publish(message)
            if self.path_callback:
                self.path_callback(message)
        self.node.create_subscription(Path, "/planned_path", path_received, 10)

        def costmap_received(message):
            if self.costmap_callback:
                self.costmap_callback(message)
        # nav2 publishes the costmap latched, so a late subscriber still gets
        # the current one instead of waiting for the next update tick.
        self.node.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", costmap_received, latched)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def request_path(self, start, goal, via_points=()):
        """Feed retained Nav2 requester through its standard RViz input topics.

        Via points go out first: the requester plans on the goal, so they have
        to be in hand before it arrives or the first plan ignores them.
        """
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Path
        stamp = self.node.get_clock().now().to_msg()
        route = Path()
        route.header.frame_id = "map"
        route.header.stamp = stamp
        for point in via_points:
            waypoint = PoseStamped()
            waypoint.header.frame_id = "map"
            waypoint.header.stamp = stamp
            waypoint.pose.position.x = float(point[0])
            waypoint.pose.position.y = float(point[1])
            waypoint.pose.orientation.w = 1.0
            route.poses.append(waypoint)
        self.via_points_publisher.publish(route)
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = "map"
        initial.header.stamp = stamp
        initial.pose.pose.position.x, initial.pose.pose.position.y, initial.pose.pose.position.z = start
        initial.pose.pose.orientation.w = 1.0
        target = PoseStamped()
        target.header.frame_id = "map"
        target.header.stamp = stamp
        target.pose.position.x, target.pose.position.y, target.pose.position.z = goal
        target.pose.orientation.w = 1.0
        self.initial_pose_publisher.publish(initial)
        self.goal_publisher.publish(target)

    def _spin(self):
        import rclpy
        from rclpy.executors import ExternalShutdownException
        last = 0.0
        try:
            while rclpy.ok() and not self._stop.is_set():
                rclpy.spin_once(self.node, timeout_sec=0.1)
                now = time.monotonic()
                if now - last >= 0.5:
                    self.rate_callback({key: rate.hz(now) for key, rate in self.rates.items()})
                    last = now
        except ExternalShutdownException:
            pass

    def shutdown(self):
        self._stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        if self.node:
            self.node.destroy_node()
            self.node = None
        if not self._owns_context:
            return
        # Tear the context down rather than letting process exit do it. An
        # unannounced departure leaves peers matching a dead reader until their
        # liveliness lease expires, which is what makes the topics look dead
        # for a while after the GUI is restarted.
        try:
            import rclpy
        except ImportError:
            return
        if rclpy.ok():
            rclpy.shutdown()
        self._owns_context = False
