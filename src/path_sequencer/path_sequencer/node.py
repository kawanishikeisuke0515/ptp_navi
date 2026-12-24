"""Send one Action goal at a time; keep ROS alive while canceling."""
import signal

from ament_index_python.packages import get_package_share_path
from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from path_control_interfaces.action import ExecutePath

from .core import load_route


class PathSequencer(Node):
    def __init__(self):
        super().__init__('path_sequencer')
        default = str(get_package_share_path('path_sequencer') / 'config/path_sequencer.yaml')
        self.declare_parameter('route_file', default)
        self.declare_parameter('world_frame_id', 'world')
        self.declare_parameter('action_name', '/path_control/execute')
        self.frame = self.get_parameter('world_frame_id').value
        self.route = load_route(self.get_parameter('route_file').value, self.frame)
        self.client = ActionClient(self, ExecutePath, self.get_parameter('action_name').value)
        self.state = 'RUNNING'
        self.index = 1
        self.stopping = False
        self.pending = False
        self.goal_handle = None
        self.cancel_sent = False
        self.done = False
        self.exit_code = 0
        self.outcome = None
        self.timer = self.create_timer(0.05, self.step)

    def finish(self, outcome, reason=''):
        if self.done:
            return
        self.outcome = outcome
        self.exit_code = 1 if outcome == 'error' else 0
        if reason:
            self.get_logger().error(reason)
        self.route.clear()
        self.index = 0
        self.state = 'IDLE'
        self.done = True

    def step(self):
        if self.done:
            return
        if self.stopping:
            if self.pending:
                return  # Acceptance may still arrive; cancel that goal too.
            if self.goal_handle is None:
                self.finish('canceled')
            elif not self.cancel_sent:
                self.cancel_sent = True
                self.goal_handle.cancel_goal_async().add_done_callback(self.cancel_response)
            elif not self.client.server_is_ready():
                # A combined launch may shut down the controller at the same time.
                self.get_logger().warning('Controller disconnected during shutdown; cancellation unconfirmed')
                self.finish('canceled')
            return
        if self.goal_handle is not None or self.pending or not self.client.server_is_ready():
            return
        start_x, start_y = self.route[self.index - 1]
        x, y = self.route[self.index]
        goal = ExecutePath.Goal()
        goal.start.header.frame_id = self.frame
        goal.start.point.x, goal.start.point.y = start_x, start_y
        goal.target.header.frame_id = self.frame
        goal.target.point.x, goal.target.point.y = x, y
        self.pending = True
        self.client.send_goal_async(goal).add_done_callback(self.accepted)

    def accepted(self, future):
        self.pending = False
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish('error', 'Goal was rejected')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.completed)
        except Exception as exc:
            self.finish('error', f'Goal request failed: {exc}')

    def cancel_response(self, future):
        try:
            future.result()
            # Always wait for the terminal result, including arrival/cancel races.
        except Exception as exc:
            self.finish('error', f'Cancellation request failed: {exc}')

    def completed(self, future):
        if self.done:
            return
        self.goal_handle = None
        try:
            result = future.result()
            if result.status == GoalStatus.STATUS_ABORTED:
                self.finish('error', f'Action aborted: {result.result.reason}')
            elif result.status == GoalStatus.STATUS_SUCCEEDED:
                self.index += 1
                if self.index == len(self.route):
                    self.finish('completed')
                elif self.stopping:
                    self.finish('canceled')
            elif result.status == GoalStatus.STATUS_CANCELED:
                self.finish('canceled')
            else:
                self.finish('error', f'Unexpected Action status: {result.status}')
        except Exception as exc:
            self.finish('error', f'Action result failed: {exc}')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    previous = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    code = 1
    try:
        node = PathSequencer()
        while rclpy.ok() and not node.done:
            node.stopping = stop_requested
            rclpy.spin_once(node, timeout_sec=0.05)
        code = node.exit_code
    except Exception as exc:
        rclpy.logging.get_logger('path_sequencer').error(str(exc))
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return code
