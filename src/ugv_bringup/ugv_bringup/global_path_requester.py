"""Request a Nav2 global path from RViz-selected start and goal poses."""

from copy import deepcopy

import rclpy
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from tf2_ros import TransformBroadcaster


class GlobalPathRequester(Node):
    """Bridge standard RViz tools to Nav2's ComputePathToPose action."""

    def __init__(self) -> None:
        super().__init__('ugv_global_path_requester')
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self.base_frame = str(self.declare_parameter('base_frame', 'base_link').value)
        self.planner_id = str(self.declare_parameter('planner_id', 'GridBased').value)
        self.initial_pose_topic = str(
            self.declare_parameter('initial_pose_topic', '/initialpose').value
        )
        self.goal_topic = str(self.declare_parameter('goal_topic', '/goal_pose').value)
        self.path_topic = str(
            self.declare_parameter('path_topic', '/planned_path').value
        )
        self.broadcast_initial_tf = bool(
            self.declare_parameter('broadcast_initial_tf', True).value
        )

        latched_qos = QoSProfile(depth=1)
        latched_qos.reliability = ReliabilityPolicy.RELIABLE
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.path_publisher = self.create_publisher(Path, self.path_topic, latched_qos)
        self.start_publisher = self.create_publisher(
            PoseStamped, '/ugv_start_pose', latched_qos
        )
        self.goal_publisher = self.create_publisher(
            PoseStamped, '/aruco_goal_pose', latched_qos
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.initial_pose_topic,
            self._initial_pose_callback,
            10,
        )
        self.create_subscription(PoseStamped, self.goal_topic, self._goal_callback, 10)
        self.action_client = ActionClient(
            self, ComputePathToPose, '/compute_path_to_pose'
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.start_pose = None
        self.pending_goal = None
        self.request_in_flight = False
        self.create_timer(0.2, self._dispatch_pending_goal)
        self.create_timer(0.1, self._broadcast_start_transform)
        self.get_logger().info(
            'Global path input ready: choose "2D Pose Estimate", then '
            '"2D Goal Pose" in RViz.'
        )

    def _as_map_pose(self, pose: PoseStamped, label: str):
        frame = pose.header.frame_id or self.map_frame
        if frame != self.map_frame:
            self.get_logger().error(
                f'{label} frame must be {self.map_frame!r}, received {frame!r}.'
            )
            return None
        result = deepcopy(pose)
        result.header.frame_id = self.map_frame
        result.header.stamp = self.get_clock().now().to_msg()
        return result

    def _initial_pose_callback(self, message: PoseWithCovarianceStamped) -> None:
        pose = PoseStamped(header=message.header, pose=message.pose.pose)
        pose = self._as_map_pose(pose, 'Initial pose')
        if pose is None:
            return
        self.start_pose = pose
        self.start_publisher.publish(pose)
        self.get_logger().info(
            f'Start set: x={pose.pose.position.x:.2f}, '
            f'y={pose.pose.position.y:.2f}. Select the ArUco goal.'
        )

    def _goal_callback(self, message: PoseStamped) -> None:
        goal = self._as_map_pose(message, 'Goal')
        if goal is None:
            return
        self.pending_goal = goal
        self.goal_publisher.publish(goal)
        if self.start_pose is None:
            self.get_logger().warning(
                'Goal saved, but no start exists. Use "2D Pose Estimate" first.'
            )
        elif self.request_in_flight:
            self.get_logger().info('A newer goal is queued after the current plan.')

    def _dispatch_pending_goal(self) -> None:
        if (
            self.start_pose is None
            or self.pending_goal is None
            or self.request_in_flight
            or not self.action_client.server_is_ready()
        ):
            return
        goal_pose = self.pending_goal
        self.pending_goal = None
        request = ComputePathToPose.Goal()
        request.start = deepcopy(self.start_pose)
        request.goal = deepcopy(goal_pose)
        request.planner_id = self.planner_id
        request.use_start = True
        self.request_in_flight = True
        future = self.action_client.send_goal_async(request)
        future.add_done_callback(self._goal_response_callback)
        self.get_logger().info(
            f'Requesting Nav2 path to x={goal_pose.pose.position.x:.2f}, '
            f'y={goal_pose.pose.position.y:.2f}...'
        )

    def _goal_response_callback(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as error:  # rclpy action transport failure
            self.request_in_flight = False
            self.get_logger().error(f'Path request failed: {error}')
            return
        if not goal_handle.accepted:
            self.request_in_flight = False
            self.get_logger().error('Nav2 rejected the path request.')
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._path_result_callback)

    def _path_result_callback(self, future) -> None:
        self.request_in_flight = False
        try:
            wrapped_result = future.result()
            path = wrapped_result.result.path
        except Exception as error:
            self.get_logger().error(f'Nav2 planning failed: {error}')
            return
        if not path.poses:
            self.get_logger().error(
                'Nav2 returned an empty path. Check that both clicks are in '
                'connected white (free) cells.'
            )
            return
        self.path_publisher.publish(path)
        self.get_logger().info(f'Published /planned_path with {len(path.poses)} poses.')

    def _broadcast_start_transform(self) -> None:
        if not self.broadcast_initial_tf:
            return
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.base_frame
        if self.start_pose is None:
            # A temporary identity pose lets the static global costmap finish
            # activating before the operator clicks a real initial pose.  No
            # path request is allowed until start_pose itself has been set.
            transform.transform.rotation.w = 1.0
        else:
            transform.transform.translation.x = self.start_pose.pose.position.x
            transform.transform.translation.y = self.start_pose.pose.position.y
            transform.transform.translation.z = self.start_pose.pose.position.z
            transform.transform.rotation = self.start_pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GlobalPathRequester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
