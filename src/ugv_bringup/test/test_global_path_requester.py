"""Tests for the RViz-to-Nav2 bridge, driven offline against a real node."""
from types import SimpleNamespace

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path

from ugv_bringup.global_path_requester import GlobalPathRequester


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


@pytest.fixture
def requester():
    node = GlobalPathRequester()
    node.published_paths = []
    node.published_starts = []
    node.published_goals = []
    node.sent_transforms = []
    node.sent_goals = []
    node.path_publisher.publish = node.published_paths.append
    node.start_publisher.publish = node.published_starts.append
    node.goal_publisher.publish = node.published_goals.append
    node.tf_broadcaster.sendTransform = node.sent_transforms.append

    def send_goal_async(request):
        node.sent_goals.append(request)
        return SimpleNamespace(add_done_callback=lambda _callback: None)

    node.action_client.server_is_ready = lambda: True
    node.action_client.send_goal_async = send_goal_async
    yield node
    node.destroy_node()


def pose_stamped(x, y, frame="map"):
    message = PoseStamped()
    message.header.frame_id = frame
    message.pose.position.x = float(x)
    message.pose.position.y = float(y)
    message.pose.orientation.w = 1.0
    return message


def initial_pose(x, y, frame="map"):
    message = PoseWithCovarianceStamped()
    message.header.frame_id = frame
    message.pose.pose.position.x = float(x)
    message.pose.pose.position.y = float(y)
    message.pose.pose.orientation.w = 1.0
    return message


def path_with(count):
    message = Path()
    message.poses = [pose_stamped(index, 0) for index in range(count)]
    return message


def result_future(path):
    return SimpleNamespace(result=lambda: SimpleNamespace(
        result=SimpleNamespace(path=path)
    ))


# -- frame handling --------------------------------------------------------


def test_a_pose_in_the_map_frame_is_accepted(requester):
    result = requester._as_map_pose(pose_stamped(1.0, 2.0), "Goal")
    assert result is not None
    assert result.header.frame_id == "map"
    assert result.pose.position.x == pytest.approx(1.0)


def test_a_pose_in_another_frame_is_rejected(requester):
    assert requester._as_map_pose(pose_stamped(1.0, 2.0, "odom"), "Goal") is None


def test_an_empty_frame_is_treated_as_the_map_frame(requester):
    result = requester._as_map_pose(pose_stamped(1.0, 2.0, ""), "Goal")
    assert result is not None
    assert result.header.frame_id == "map"


def test_the_incoming_message_is_not_mutated(requester):
    message = pose_stamped(1.0, 2.0, "")
    requester._as_map_pose(message, "Goal")
    assert message.header.frame_id == ""


# -- start and goal capture ------------------------------------------------


def test_initial_pose_becomes_the_start(requester):
    requester._initial_pose_callback(initial_pose(1.0, 2.0))
    assert requester.start_pose.pose.position.x == pytest.approx(1.0)
    assert len(requester.published_starts) == 1


def test_an_initial_pose_in_a_bad_frame_is_not_stored(requester):
    requester._initial_pose_callback(initial_pose(1.0, 2.0, "odom"))
    assert requester.start_pose is None
    assert requester.published_starts == []


def test_a_goal_is_queued_and_echoed(requester):
    requester._goal_callback(pose_stamped(3.0, 4.0))
    assert requester.pending_goal.pose.position.x == pytest.approx(3.0)
    assert len(requester.published_goals) == 1


def test_a_goal_without_a_start_is_kept_but_not_dispatched(requester):
    requester._goal_callback(pose_stamped(3.0, 4.0))
    requester._dispatch_pending_goal()
    assert requester.pending_goal is not None
    assert requester.sent_goals == []


# -- dispatch guards -------------------------------------------------------


def test_a_complete_pair_is_dispatched_with_the_explicit_start(requester):
    requester._initial_pose_callback(initial_pose(1.0, 1.0))
    requester._goal_callback(pose_stamped(5.0, 5.0))
    requester._dispatch_pending_goal()

    assert len(requester.sent_goals) == 1
    request = requester.sent_goals[0]
    # Without AMCL the planner must be told where to start from.
    assert request.use_start is True
    assert request.start.pose.position.x == pytest.approx(1.0)
    assert request.goal.pose.position.x == pytest.approx(5.0)
    assert request.planner_id == requester.planner_id
    assert requester.pending_goal is None
    assert requester.request_in_flight is True


def test_nothing_is_dispatched_before_the_action_server_is_ready(requester):
    requester.action_client.server_is_ready = lambda: False
    requester._initial_pose_callback(initial_pose(1.0, 1.0))
    requester._goal_callback(pose_stamped(5.0, 5.0))
    requester._dispatch_pending_goal()
    assert requester.sent_goals == []
    assert requester.pending_goal is not None


def test_only_one_request_is_in_flight_at_a_time(requester):
    requester._initial_pose_callback(initial_pose(1.0, 1.0))
    requester._goal_callback(pose_stamped(5.0, 5.0))
    requester._dispatch_pending_goal()
    requester._goal_callback(pose_stamped(6.0, 6.0))
    requester._dispatch_pending_goal()
    assert len(requester.sent_goals) == 1


def test_a_queued_goal_is_dispatched_once_the_previous_one_finishes(requester):
    requester._initial_pose_callback(initial_pose(1.0, 1.0))
    requester._goal_callback(pose_stamped(5.0, 5.0))
    requester._dispatch_pending_goal()
    requester._goal_callback(pose_stamped(6.0, 6.0))

    requester._path_result_callback(result_future(path_with(3)))
    requester._dispatch_pending_goal()

    assert len(requester.sent_goals) == 2
    assert requester.sent_goals[1].goal.pose.position.x == pytest.approx(6.0)


# -- result handling -------------------------------------------------------


def test_a_planned_path_is_published(requester):
    requester.request_in_flight = True
    requester._path_result_callback(result_future(path_with(4)))
    assert len(requester.published_paths) == 1
    assert len(requester.published_paths[0].poses) == 4
    assert requester.request_in_flight is False


def test_an_empty_path_is_not_published(requester):
    requester.request_in_flight = True
    requester._path_result_callback(result_future(path_with(0)))
    assert requester.published_paths == []
    assert requester.request_in_flight is False


def test_a_planning_failure_releases_the_in_flight_flag(requester):
    requester.request_in_flight = True

    def raising():
        raise RuntimeError("planner crashed")

    requester._path_result_callback(SimpleNamespace(result=raising))
    assert requester.request_in_flight is False
    assert requester.published_paths == []


def test_a_rejected_goal_releases_the_in_flight_flag(requester):
    requester.request_in_flight = True
    rejected = SimpleNamespace(accepted=False)
    requester._goal_response_callback(SimpleNamespace(result=lambda: rejected))
    assert requester.request_in_flight is False


def test_a_transport_failure_releases_the_in_flight_flag(requester):
    requester.request_in_flight = True

    def raising():
        raise RuntimeError("transport down")

    requester._goal_response_callback(SimpleNamespace(result=raising))
    assert requester.request_in_flight is False


# -- start transform -------------------------------------------------------


def test_an_identity_transform_is_broadcast_before_a_start_is_chosen(requester):
    """The static costmap needs a TF to activate before the operator clicks."""
    requester._broadcast_start_transform()
    transform = requester.sent_transforms[-1]
    assert transform.header.frame_id == "map"
    assert transform.child_frame_id == "base_link"
    assert transform.transform.translation.x == pytest.approx(0.0)
    assert transform.transform.rotation.w == pytest.approx(1.0)


def test_the_transform_follows_the_chosen_start(requester):
    requester._initial_pose_callback(initial_pose(2.0, 3.0))
    requester._broadcast_start_transform()
    transform = requester.sent_transforms[-1]
    assert transform.transform.translation.x == pytest.approx(2.0)
    assert transform.transform.translation.y == pytest.approx(3.0)


def test_the_transform_can_be_disabled_for_real_localization(requester):
    requester.broadcast_initial_tf = False
    requester._broadcast_start_transform()
    assert requester.sent_transforms == []


# -- via points ------------------------------------------------------------


def via_path(*points, frame="map"):
    message = Path()
    message.header.frame_id = frame
    message.poses = [pose_stamped(x, y, frame) for x, y in points]
    return message


def test_via_points_split_the_request_into_legs(requester):
    requester._via_points_callback(via_path((2.0, 0.0), (2.0, 4.0)))
    requester._initial_pose_callback(initial_pose(0.0, 0.0))
    requester._goal_callback(pose_stamped(6.0, 4.0))

    requester._dispatch_pending_goal()

    assert len(requester._pending_legs) == 3
    assert len(requester.sent_goals) == 1
    assert requester.sent_goals[0].start.pose.position.x == pytest.approx(0.0)
    assert requester.sent_goals[0].goal.pose.position.y == pytest.approx(0.0)
    assert requester.sent_goals[0].goal.pose.position.x == pytest.approx(2.0)


def test_each_leg_starts_where_the_previous_one_ended(requester):
    requester._via_points_callback(via_path((2.0, 0.0)))
    requester._initial_pose_callback(initial_pose(0.0, 0.0))
    requester._goal_callback(pose_stamped(6.0, 4.0))
    requester._dispatch_pending_goal()

    requester._path_result_callback(result_future(path_with(3)))

    assert len(requester.sent_goals) == 2
    assert requester.sent_goals[1].start.pose.position.x == pytest.approx(2.0)
    assert requester.sent_goals[1].goal.pose.position.x == pytest.approx(6.0)
    assert requester.published_paths == []


def test_the_legs_are_published_as_one_path_without_a_repeated_join(requester):
    requester._via_points_callback(via_path((2.0, 0.0)))
    requester._initial_pose_callback(initial_pose(0.0, 0.0))
    requester._goal_callback(pose_stamped(6.0, 4.0))
    requester._dispatch_pending_goal()

    requester._path_result_callback(result_future(path_with(3)))
    requester._path_result_callback(result_future(path_with(4)))

    assert len(requester.published_paths) == 1
    # 3 + 4 poses, less the one both legs share at the via point.
    assert len(requester.published_paths[0].poses) == 6


def test_a_failed_leg_discards_the_whole_route(requester):
    requester._via_points_callback(via_path((2.0, 0.0)))
    requester._initial_pose_callback(initial_pose(0.0, 0.0))
    requester._goal_callback(pose_stamped(6.0, 4.0))
    requester._dispatch_pending_goal()
    requester._path_result_callback(result_future(path_with(3)))

    requester._path_result_callback(result_future(path_with(0)))

    assert requester.published_paths == []
    assert requester._pending_legs == []
    assert requester._planned_poses == []


def test_via_points_in_another_frame_are_rejected(requester):
    requester._via_points_callback(via_path((2.0, 0.0), frame="odom"))
    assert requester.via_points == []


def test_no_via_points_still_sends_one_leg(requester):
    requester._initial_pose_callback(initial_pose(0.0, 0.0))
    requester._goal_callback(pose_stamped(6.0, 4.0))

    requester._dispatch_pending_goal()
    requester._path_result_callback(result_future(path_with(4)))

    assert len(requester.sent_goals) == 1
    assert len(requester.published_paths) == 1
    assert len(requester.published_paths[0].poses) == 4


# -- snapping a pose off its own body --------------------------------------


def costmap(values, resolution=1.0, origin=(0.0, 0.0)):
    """values: rows of costs, row 0 at minimum y."""
    grid = OccupancyGrid()
    grid.info.resolution = resolution
    grid.info.height = len(values)
    grid.info.width = len(values[0])
    grid.info.origin.position.x, grid.info.origin.position.y = origin
    grid.data = [cost for row in values for cost in row]
    return grid


def test_a_pose_on_an_obstacle_moves_to_the_nearest_free_cell(requester):
    requester.snap_radius = 3.0
    requester._costmap_callback(costmap([[0, 0, 0], [0, 100, 0], [0, 0, 0]]))

    moved = requester._snapped(pose_stamped(1.5, 1.5), "Start")

    assert (moved.pose.position.x, moved.pose.position.y) != (1.5, 1.5)
    assert requester._cost_at(moved.pose.position.x, moved.pose.position.y) == 0


def test_a_pose_already_in_free_space_is_left_alone(requester):
    requester._costmap_callback(costmap([[0, 0, 0], [0, 100, 0], [0, 0, 0]]))

    moved = requester._snapped(pose_stamped(0.5, 0.5), "Start")

    assert moved.pose.position.x == pytest.approx(0.5)
    assert moved.pose.position.y == pytest.approx(0.5)


def test_the_inscribed_ring_counts_as_an_obstacle(requester):
    # NavFn refuses 253, which the OccupancyGrid carries as 99.
    requester.snap_radius = 3.0
    requester._costmap_callback(costmap([[0, 0, 0], [0, 99, 0], [0, 0, 0]]))

    moved = requester._snapped(pose_stamped(1.5, 1.5), "Start")

    assert (moved.pose.position.x, moved.pose.position.y) != (1.5, 1.5)


def test_unknown_space_is_snappable_only_when_the_planner_allows_it(requester):
    requester.snap_radius = 3.0
    requester._costmap_callback(costmap([[-1, -1, -1], [-1, 100, -1], [-1, -1, -1]]))

    requester.snap_through_unknown = True
    moved = requester._snapped(pose_stamped(1.5, 1.5), "Start")
    assert (moved.pose.position.x, moved.pose.position.y) != (1.5, 1.5)

    requester.snap_through_unknown = False
    unchanged = requester._snapped(pose_stamped(1.5, 1.5), "Start")
    assert (unchanged.pose.position.x, unchanged.pose.position.y) == (1.5, 1.5)


def test_a_pose_is_not_snapped_without_a_costmap(requester):
    moved = requester._snapped(pose_stamped(1.5, 1.5), "Start")
    assert moved.pose.position.x == pytest.approx(1.5)


def test_snapping_applies_to_start_via_and_goal(requester):
    requester.snap_radius = 3.0
    requester._costmap_callback(
        costmap([[0, 0, 0, 0], [0, 100, 0, 0], [0, 0, 0, 100], [100, 0, 0, 0]])
    )
    requester._via_points_callback(via_path((3.5, 2.5)))
    requester._initial_pose_callback(initial_pose(1.5, 1.5))
    requester._goal_callback(pose_stamped(0.5, 3.5))

    requester._dispatch_pending_goal()

    sent = requester.sent_goals[0]
    assert (sent.start.pose.position.x, sent.start.pose.position.y) != (1.5, 1.5)
    assert (sent.goal.pose.position.x, sent.goal.pose.position.y) != (3.5, 2.5)
    last = requester._pending_legs[-1][1]
    assert (last.pose.position.x, last.pose.position.y) != (0.5, 3.5)
