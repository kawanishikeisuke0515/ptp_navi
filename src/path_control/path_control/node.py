"""ROS Action server for straight path control on a single-threaded executor."""
from dataclasses import fields
import json
import math
import signal

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.task import Future
from path_control_interfaces.action import ExecutePath
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool, String
from lidar_obstacle_interfaces.msg import ObstacleGroupArray
from .core import Config, Controller


class PathControl(Node):
    def __init__(self):
        super().__init__('path_control')
        parameters = {f.name: f.default for f in fields(Config)}
        parameters.update(action_name='/path_control/execute',
                          pose_topic='/uwb/robot_pose', command_topic='/rov_cmd_vel',
                          status_topic='/path_control/status', world_frame_id='world',
                          obstacle_topic='/lidar/obstacle_detected',
                          obstacle_groups_topic='/lidar/obstacle_groups')
        for key, value in parameters.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        values = {key: self.get_parameter(key).value for key in parameters}
        for key in ('action_name', 'pose_topic', 'command_topic', 'status_topic', 'world_frame_id', 'obstacle_topic', 'obstacle_groups_topic'):
            if not values[key].strip():
                raise ValueError(f'{key} must not be empty')
        self.obstacle_groups_frame = None
        self.world_frame = values['world_frame_id']
        config = Config(**{f.name: values[f.name] for f in fields(Config)})
        self.control = Controller(config, self.now())
        self.command_pub = self.create_publisher(Twist, values['command_topic'], 1)
        self.status_pub = self.create_publisher(String, values['status_topic'], 10)
        self.create_subscription(PoseStamped, values['pose_topic'], self.receive, 10)
        self.create_subscription(Bool, values['obstacle_topic'], self.receive_obstacle, 1)
        self.create_subscription(ObstacleGroupArray, values['obstacle_groups_topic'],
                                 self.receive_obstacle_groups, 10)
        self.create_timer(1.0 / config.control_rate_hz, self.update,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.goal_handle = None
        self.result_future = None
        self.goal_reserved = False
        self.action_server = ActionServer(
            self, ExecutePath, values['action_name'], self.execute_goal,
            goal_callback=self.accept_goal, cancel_callback=self.cancel_goal,
            handle_accepted_callback=self.start_goal)
        self.get_logger().info('Path control ready: waiting for an Action goal')

    def accept_goal(self, request):
        if self.goal_reserved:
            return GoalResponse.REJECT
        for point in (request.start, request.target):
            if (point.header.frame_id != self.world_frame or
                    not all(math.isfinite(v) for v in
                            (point.point.x, point.point.y, point.point.z)) or
                    point.point.z != 0.):
                return GoalResponse.REJECT
        # Reserve immediately, including the interval before the accepted callback.
        self.goal_reserved = True
        return GoalResponse.ACCEPT

    def start_goal(self, handle):
        self.goal_handle = handle
        self.result_future = Future()
        self.control.start_goal(
            (handle.request.start.point.x, handle.request.start.point.y),
            (handle.request.target.point.x, handle.request.target.point.y))
        self.command_pub.publish(Twist())
        self.publish_status()
        handle.execute()

    def cancel_goal(self, handle):
        if handle is not self.goal_handle or not self.control.cancel():
            return CancelResponse.REJECT
        self.command_pub.publish(Twist())
        self.publish_status()
        # rclpy changes the handle to CANCELING after this callback returns.
        # The next timer tick completes cancellation after that transition.
        return CancelResponse.ACCEPT

    async def execute_goal(self, handle):
        state, reason = await self.result_future
        if state == 'COMPLETE':
            handle.succeed()
        elif state == 'CANCELED':
            handle.canceled()
        else:
            handle.abort()
        result = ExecutePath.Result(reason=reason)
        self.control.idle()
        self.goal_handle = None
        self.result_future = None
        self.goal_reserved = False
        self.publish_status()
        return result

    def settle_goal(self):
        if (self.result_future is None or self.result_future.done() or
                self.control.result is None):
            return
        # ROS Action cancellation must be accepted before marking the handle canceled.
        if (self.control.result[0] == 'CANCELED' and
                not self.goal_handle.is_cancel_requested):
            return
        self.command_pub.publish(Twist())
        self.publish_status()
        self.result_future.set_result(self.control.result)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def receive(self, msg):
        now = self.now()
        q = msg.pose.orientation
        values = (q.x, q.y, q.z, q.w)
        norm = math.hypot(*values)
        if msg.header.frame_id != self.world_frame:
            self.control.fail('frame_mismatch')
        elif not all(math.isfinite(v) for v in values) or abs(norm - 1.) > 0.01:
            self.control.fail('invalid_quaternion')
        elif not math.isfinite(msg.pose.position.z):
            self.control.fail('nonfinite_pose')
        else:
            x, y, z, w = (v / norm for v in values)
            yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
            self.control.receive(msg.pose.position.x, msg.pose.position.y, yaw,
                                 msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, now)
        # Publish immediately on invalid input or transition into a stopping state.
        if self.control.state != 'DRIVE':
            self.command_pub.publish(Twist())
        self.settle_goal()

    def receive_obstacle(self, msg):
        self.control.receive_obstacle(msg.data, self.now())
        if self.control.state != 'DRIVE':
            self.command_pub.publish(Twist())
        self.settle_goal()

    def receive_obstacle_groups(self, msg):
        if not msg.header.frame_id or (self.obstacle_groups_frame is not None and
                                      msg.header.frame_id != self.obstacle_groups_frame):
            self.control.reject_obstacle_groups('obstacle_groups_frame_mismatch')
        else:
            self.obstacle_groups_frame = msg.header.frame_id
            self.control.receive_obstacle_groups(
                [(g.distance_m, g.angle_rad) for g in msg.groups],
                msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9, self.now())
        if self.control.state != 'DRIVE':
            self.command_pub.publish(Twist())
        self.settle_goal()

    def update(self):
        vx, vy, omega = self.control.tick(self.now())
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, omega
        self.command_pub.publish(msg)
        self.publish_status()
        self.settle_goal()

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps({
            'state': self.control.state, 'reason': self.control.reason,
            'error': self.control.state == 'ERROR',
            'init_samples': 0, 'start': self.control.a,
            'goal': self.control.goal,
        }, allow_nan=False)))

    def destroy_node(self):
        if hasattr(self, 'command_pub'):
            self.command_pub.publish(Twist())
        if hasattr(self, 'action_server'):
            self.action_server.destroy()
        return super().destroy_node()


def main(args=None):
    from rclpy.signals import SignalHandlerOptions

    # Keep publishers valid until the final zero command has been sent.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, request_stop)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        node = PathControl()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
