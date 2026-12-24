"""Exercise Action lifecycle and stopping commands through real ROS messages."""
import json
import math
import time

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from lidar_obstacle_interfaces.msg import ObstacleGroup, ObstacleGroupArray
from path_control_interfaces.action import ExecutePath
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String

from path_control.node import PathControl


@pytest.fixture
def rig():
    rclpy.init(args=['--ros-args',
                     '-p', 'pose_topic:=/test_path/pose',
                     '-p', 'command_topic:=/test_path/cmd',
                     '-p', 'status_topic:=/test_path/status',
                     '-p', 'obstacle_topic:=/test_path/obstacle',
                     '-p', 'obstacle_groups_topic:=/test_path/groups',
                     '-p', 'action_name:=/test_path/execute'])
    controller = PathControl()
    probe = Node('path_control_test')
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(probe)
    client = ActionClient(probe, ExecutePath, '/test_path/execute')
    pose = probe.create_publisher(PoseStamped, '/test_path/pose', 10)
    obstacle = probe.create_publisher(Bool, '/test_path/obstacle', 10)
    groups = probe.create_publisher(ObstacleGroupArray, '/test_path/groups', 10)
    commands, statuses = [], []
    probe.create_subscription(Twist, '/test_path/cmd', commands.append, 10)
    probe.create_subscription(String, '/test_path/status',
                              lambda m: statuses.append(json.loads(m.data)), 10)

    class Rig:
        def wait(self, condition):
            deadline = time.monotonic() + 5.
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
                if condition():
                    return
            pytest.fail('ROS Action/topic condition timed out')

        def goal(self, x=2., y=0., frame='world', z=0.,
                 start=(0., 0.), start_frame='world', start_z=0.):
            request = ExecutePath.Goal()
            request.start.header.frame_id = start_frame
            request.start.point.x, request.start.point.y = start
            request.start.point.z = start_z
            request.target.header.frame_id = frame
            request.target.point.x, request.target.point.y, request.target.point.z = x, y, z
            pending = client.send_goal_async(request)
            self.wait(pending.done)
            return pending.result()

        def pose(self, x=0., y=0., frame='world'):
            msg = PoseStamped()
            msg.header.frame_id = frame
            msg.header.stamp = probe.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = x, y
            msg.pose.orientation.w = 1.
            pose.publish(msg)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if frame == 'world':
                self.wait(lambda: controller.control.stamp == stamp)
            return msg

        def drive(self):
            self.pose()
            self.wait(lambda: controller.control.state == 'DRIVE')

        def result(self, handle, expected, reason):
            future = handle.get_result_async()
            self.wait(future.done)
            assert future.result().status == expected
            assert future.result().result.reason == reason
            self.wait(lambda: statuses and statuses[-1]['state'] == 'IDLE' and
                      statuses[-1]['start'] is None and statuses[-1]['goal'] is None)
            assert controller.control.goal is None
            assert statuses[-1]['start'] is None and statuses[-1]['goal'] is None

        def cancel(self, handle):
            future = handle.cancel_goal_async()
            self.wait(future.done)
            assert len(future.result().goals_canceling) == 1
            self.result(handle, GoalStatus.STATUS_CANCELED, 'client_cancel')

    rig = Rig()
    rig.controller, rig.obstacle, rig.groups = controller, obstacle, groups
    rig.probe, rig.commands, rig.statuses = probe, commands, statuses
    try:
        rig.wait(lambda: client.server_is_ready() and statuses and
                 pose.get_subscription_count() and obstacle.get_subscription_count() and
                 groups.get_subscription_count())
        yield rig
    finally:
        client.destroy()
        executor.shutdown()
        controller.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


def test_idle_invalid_goals_success_and_consecutive_segments(rig):
    assert rig.controller.control.state == 'IDLE'
    rig.pose()
    assert rig.controller.control.goal is None
    assert all(m.linear.x == 0. and m.linear.y == 0. for m in rig.commands)
    for args in [(2., 0., 'wrong'), (math.nan, 0.), (2., 0., 'world', 1.)]:
        assert not rig.goal(*args).accepted
    for kwargs in ({'start_frame': 'wrong'}, {'start_frame': ''},
                   {'start': (math.nan, 0.)}, {'start_z': 1.}):
        assert not rig.goal(**kwargs).accepted
    for target in (2., 3.):
        handle = rig.goal(target)
        assert handle.accepted
        assert not rig.goal(4.).accepted
        assert rig.controller.control.state == 'IDLE'
        rig.commands.clear()
        rig.wait(lambda: rig.commands)
        assert all(m == Twist() for m in rig.commands)
        rig.drive()
        assert rig.controller.control.a == (0., 0.)
        rig.commands.clear()
        rig.wait(lambda: rig.commands and rig.commands[-1].linear.x > 0.)
        rig.pose(target)
        rig.result(handle, GoalStatus.STATUS_SUCCEEDED, 'goal_reached')
        assert rig.commands[-1] == Twist()
    assert not rig.controller.set_parameters([Parameter('heading_gain', value=3.)])[0].successful


@pytest.mark.parametrize('state', ['IDLE', 'DRIVE', 'PAUSE'])
def test_cancel_each_running_state_and_accept_new_goal(rig, state):
    handle = rig.goal()
    if state != 'IDLE':
        rig.drive()
    if state == 'PAUSE':
        rig.obstacle.publish(Bool(data=True))
        rig.wait(lambda: rig.controller.control.state == 'PAUSE')
    rig.cancel(handle)
    assert rig.commands[-1] == Twist()
    next_handle = rig.goal(3.)
    assert next_handle.accepted and rig.controller.control.state == 'IDLE'
    rig.cancel(next_handle)


def test_invalid_pose_aborts_and_cannot_restart_without_goal(rig):
    handle = rig.goal()
    rig.drive()
    rig.pose(frame='wrong')
    rig.result(handle, GoalStatus.STATUS_ABORTED, 'frame_mismatch')
    rig.pose()
    assert rig.controller.control.state == 'IDLE'
    next_handle = rig.goal()
    rig.drive()
    rig.pose(2.)
    rig.result(next_handle, GoalStatus.STATUS_SUCCEEDED, 'goal_reached')


def test_initial_pose_at_goal_and_arrival_while_paused(rig):
    handle = rig.goal(0.)
    rig.pose()
    rig.pose()
    rig.result(handle, GoalStatus.STATUS_SUCCEEDED, 'goal_reached')
    handle = rig.goal()
    rig.drive()
    rig.obstacle.publish(Bool(data=True))
    rig.wait(lambda: rig.controller.control.state == 'PAUSE')
    rig.pose(2.)
    rig.result(handle, GoalStatus.STATUS_SUCCEEDED, 'goal_reached')


def test_avoidance_empty_groups_and_pause_resume(rig):
    handle = rig.goal()
    rig.drive()
    groups = ObstacleGroupArray()
    groups.header.frame_id = 'base_link'
    groups.header.stamp = rig.probe.get_clock().now().to_msg()
    groups.groups = [ObstacleGroup(distance_m=.5, angle_rad=0.)]
    rig.groups.publish(groups)
    rig.wait(lambda: rig.controller.control.nearest_obstacle is not None)
    rig.commands.clear()
    scale = .15 / math.hypot(-.33, -.28)
    rig.wait(lambda: rig.commands and abs(rig.commands[-1].linear.x + .33 * scale) < 1e-6)
    assert rig.commands[-1].linear.y == pytest.approx(-.28 * scale)
    groups.header.stamp = rig.probe.get_clock().now().to_msg()
    groups.groups = []
    rig.groups.publish(groups)
    rig.wait(lambda: rig.controller.control.nearest_obstacle is None)
    rig.obstacle.publish(Bool(data=True))
    rig.wait(lambda: rig.controller.control.state == 'PAUSE')
    rig.obstacle.publish(Bool(data=False))
    rig.wait(lambda: rig.controller.control.obstacle_clear_started is not None)
    start = rig.controller.control.obstacle_clear_started
    rig.wait(lambda: rig.controller.now() - start >= 1.05)
    assert rig.controller.control.state == 'PAUSE'
    rig.obstacle.publish(Bool(data=False))
    rig.wait(lambda: rig.controller.control.state == 'DRIVE')
    rig.cancel(handle)


def test_group_error_requires_new_goal_and_fixed_message(rig):
    handle = rig.goal()
    rig.drive()
    groups = ObstacleGroupArray()
    groups.header.frame_id = ''
    rig.groups.publish(groups)
    rig.result(handle, GoalStatus.STATUS_ABORTED, 'obstacle_groups_frame_mismatch')
    groups.header.frame_id = 'base_link'
    groups.header.stamp = rig.probe.get_clock().now().to_msg()
    rig.groups.publish(groups)
    rig.wait(lambda: rig.controller.control.groups_error is None)
    handle = rig.goal()
    rig.drive()
    rig.cancel(handle)


def test_cancel_before_arrival_has_one_canceled_result(rig):
    handle = rig.goal()
    rig.drive()
    future = handle.cancel_goal_async()
    rig.wait(future.done)
    # A subsequent arrival cannot replace an accepted cancellation.
    msg = PoseStamped()
    msg.header.frame_id = 'world'
    msg.header.stamp = rig.probe.get_clock().now().to_msg()
    msg.pose.position.x = 2.
    msg.pose.orientation.w = 1.
    rig.controller.receive(msg)
    rig.result(handle, GoalStatus.STATUS_CANCELED, 'client_cancel')


def test_arrival_before_cancel_keeps_success(rig):
    handle = rig.goal()
    rig.drive()
    rig.pose(2.)
    future = handle.cancel_goal_async()
    rig.wait(future.done)
    assert not future.result().goals_canceling
    rig.result(handle, GoalStatus.STATUS_SUCCEEDED, 'goal_reached')


@pytest.mark.parametrize('frame, expected, reason', [
    ('wrong', GoalStatus.STATUS_ABORTED, 'frame_mismatch'),
    ('world', GoalStatus.STATUS_ABORTED, 'degenerate_path'),
])
def test_first_pose_can_abort_while_waiting_in_idle(rig, frame, expected, reason):
    handle = rig.goal(0.)
    assert handle.accepted and rig.controller.control.state == 'IDLE'
    rig.pose(1., frame=frame)
    rig.result(handle, expected, reason)
    assert rig.commands[-1] == Twist()


def test_explicit_start_is_logged_and_first_pose_tracks_that_line(rig):
    rig.pose(1., 0.)  # A retained pose alone must not start this segment.
    handle = rig.goal(3., start=(1., 1.))
    assert handle.accepted and rig.controller.control.state == 'IDLE'
    rig.wait(lambda: rig.statuses[-1]['start'] == [1., 1.])
    assert rig.statuses[-1]['state'] == 'IDLE'
    assert rig.statuses[-1]['init_samples'] == 0
    rig.pose(1., 0.)
    assert rig.controller.control.state == 'DRIVE'
    rig.commands.clear()
    rig.wait(lambda: rig.commands and rig.commands[-1].linear.y < 0.)
    assert rig.controller.control.a == (1., 1.)
    rig.cancel(handle)
