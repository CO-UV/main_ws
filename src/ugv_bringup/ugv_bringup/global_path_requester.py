"""Request a Nav2 global path from RViz-selected start and goal poses.

Two things this does beyond forwarding the clicks:

Via points. NavFn returns the cheapest route, and the cheapest route is not
always the one the mission wants -- around the outside of an obstacle field
rather than through the first gap in it. A route like that cannot be asked for
by tuning costs, only by naming points it has to pass through, so the mission
publishes them and the path is planned leg by leg and joined.

Snapping. The 2.5D map marks anything standing above the ground, which
includes the rover and the survivor themselves. Start and goal therefore land
on obstacles in their own map and Nav2 refuses both. Each pose is moved to the
nearest cell the planner will accept, within a small radius, before it is sent.
"""

from copy import deepcopy

import rclpy
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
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
        self.via_points_topic = str(
            self.declare_parameter('via_points_topic', '/mission/via_points').value
        )
        self.costmap_topic = str(
            self.declare_parameter(
                'costmap_topic', '/global_costmap/costmap'
            ).value
        )
        # How far a pose may be moved to get it off an obstacle. Larger than
        # the rover's own footprint, smaller than the gaps it has to aim for.
        self.snap_radius = float(self.declare_parameter('snap_radius', 0.60).value)
        # nav_msgs/OccupancyGrid carries the costmap scaled to 0-100, where 99
        # is the inscribed ring NavFn treats as an obstacle.
        self.max_pose_cost = int(self.declare_parameter('max_pose_cost', 98).value)
        # Must match the planner's allow_unknown, or a pose is snapped into
        # space the planner will then refuse to leave.
        self.snap_through_unknown = bool(
            self.declare_parameter('snap_through_unknown', True).value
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
        self.create_subscription(
            Path, self.via_points_topic, self._via_points_callback, latched_qos
        )
        self.create_subscription(
            OccupancyGrid, self.costmap_topic, self._costmap_callback, latched_qos
        )
        self.action_client = ActionClient(
            self, ComputePathToPose, '/compute_path_to_pose'
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.start_pose = None
        self.pending_goal = None
        self.request_in_flight = False
        self.via_points = []
        self.costmap = None
        #: Remaining legs of the current request, and what has been planned so
        #: far. A request with no via points is one leg, exactly as before.
        self._pending_legs = []
        self._planned_poses = []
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

    def _via_points_callback(self, message: Path) -> None:
        """Points the next plan has to pass through, in order."""
        points = []
        for pose in message.poses:
            resolved = self._as_map_pose(pose, 'Via point')
            if resolved is None:
                return
            points.append(resolved)
        self.via_points = points
        self.get_logger().info(f'Via points set: {len(points)}.')

    def _costmap_callback(self, message: OccupancyGrid) -> None:
        self.costmap = message

    def _cost_at(self, x: float, y: float):
        """Costmap value under a map-frame point, or None if off the grid."""
        grid = self.costmap
        if grid is None:
            return None
        info = grid.info
        column = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        if not (0 <= column < info.width and 0 <= row < info.height):
            return None
        return grid.data[row * info.width + column]

    def _is_plannable(self, cost) -> bool:
        if cost is None:
            return False
        if cost < 0:
            return self.snap_through_unknown
        return cost <= self.max_pose_cost

    def _snapped(self, pose: PoseStamped, label: str) -> PoseStamped:
        """Move a pose off an obstacle, onto the nearest cell Nav2 accepts.

        The rover and the survivor are both objects standing on the ground, so
        the map marks the cells they occupy and a plan from or to their marker
        is rejected outright. Searching outwards a ring at a time keeps the
        pose as close to the marker as the map allows.
        """
        grid = self.costmap
        if grid is None or self._is_plannable(
            self._cost_at(pose.pose.position.x, pose.pose.position.y)
        ):
            return pose
        step = grid.info.resolution
        rings = max(1, int(self.snap_radius / step))
        origin_x, origin_y = pose.pose.position.x, pose.pose.position.y
        for ring in range(1, rings + 1):
            best = None
            for row in range(-ring, ring + 1):
                for column in range(-ring, ring + 1):
                    if max(abs(row), abs(column)) != ring:
                        continue
                    x = origin_x + column * step
                    y = origin_y + row * step
                    if not self._is_plannable(self._cost_at(x, y)):
                        continue
                    distance = row * row + column * column
                    if best is None or distance < best[0]:
                        best = (distance, x, y)
            if best is not None:
                moved = deepcopy(pose)
                moved.pose.position.x, moved.pose.position.y = best[1], best[2]
                self.get_logger().info(
                    f'{label} sits on an obstacle; moved '
                    f'{(best[0] ** 0.5) * step:.2f} m to the nearest free cell.'
                )
                return moved
        self.get_logger().warning(
            f'{label} sits on an obstacle and nothing within '
            f'{self.snap_radius:.2f} m is plannable. Sending it unchanged.'
        )
        return pose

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
        waypoints = (
            [self._snapped(self.start_pose, 'Start')]
            + [self._snapped(point, 'Via point') for point in self.via_points]
            + [self._snapped(goal_pose, 'Goal')]
        )
        self._pending_legs = list(zip(waypoints, waypoints[1:]))
        self._planned_poses = []
        if len(self._pending_legs) > 1:
            self.get_logger().info(
                f'Planning {len(self._pending_legs)} legs through '
                f'{len(self.via_points)} via point(s).'
            )
        self._dispatch_next_leg()

    def _dispatch_next_leg(self) -> None:
        start, goal_pose = self._pending_legs[0]
        request = ComputePathToPose.Goal()
        request.start = deepcopy(start)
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
            self._abandon_request(f'Path request failed: {error}')
            return
        if not goal_handle.accepted:
            self.request_in_flight = False
            self._abandon_request('Nav2 rejected the path request.')
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._path_result_callback)

    def _path_result_callback(self, future) -> None:
        self.request_in_flight = False
        try:
            wrapped_result = future.result()
            path = wrapped_result.result.path
        except Exception as error:
            self._abandon_request(f'Nav2 planning failed: {error}')
            return
        if not path.poses:
            self._abandon_request(
                'Nav2 returned an empty path. Check that both clicks are in '
                'connected white (free) cells.'
            )
            return
        # The legs meet at a shared pose; keeping both would put a duplicate
        # into the joined path and a zero-length segment into the waypoints.
        first = 1 if self._planned_poses else 0
        self._planned_poses.extend(path.poses[first:])
        if self._pending_legs:
            self._pending_legs.pop(0)
        if self._pending_legs:
            self._dispatch_next_leg()
            return
        joined = Path()
        joined.header = path.header
        joined.poses = self._planned_poses
        self._planned_poses = []
        self.path_publisher.publish(joined)
        self.get_logger().info(
            f'Published /planned_path with {len(joined.poses)} poses.'
        )

    def _abandon_request(self, reason: str) -> None:
        """Drop the whole route. Half a route is worse than none of it."""
        if self._pending_legs and len(self._planned_poses) > 0:
            reason += ' The legs already planned are discarded.'
        self._pending_legs = []
        self._planned_poses = []
        self.get_logger().error(reason)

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
