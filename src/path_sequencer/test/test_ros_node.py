"""Exercise the client with a real ROS Action server, without hardware."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from path_control_interfaces.action import ExecutePath
from path_sequencer.node import PathSequencer


@pytest.fixture
def rig(tmp_path):
    route = tmp_path / 'route.yaml'
    route.write_text('frame_id: world\nsegments:\n'
                     '  - start: {x: -1, y: 0}\n    target: {x: 1, y: 0}\n'
                     '  - start: {x: 3, y: 4}\n    target: {x: 2, y: 0}\n')
    action = f'/test_sequence_{os.getpid()}/execute'
    rclpy.init(args=['--ros-args', '-p', f'route_file:={route}', '-p', f'action_name:={action}'])
    server_node = Node('sequence_test_server')
    executor = SingleThreadedExecutor()
    executor.add_node(server_node)

    class Rig:
        server = None
        seq = None
        mode = 'success'
        handles = []
        pending = []

        def wait(self, predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
                if predicate():
                    return
            pytest.fail('Action condition timed out')

        def spin_for(self, seconds=.2):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)

        async def execute(self, handle):
            self.handles.append(handle)
            future = Future(executor=executor)
            self.pending.append(future)
            mode = await future
            if mode == 'success':
                handle.succeed()
            elif mode == 'abort':
                handle.abort()
            else:
                handle.canceled()
            return ExecutePath.Result(reason=mode)

        def cancel(self, handle):
            return CancelResponse.ACCEPT

        def start_server(self):
            self.server = ActionServer(
                server_node, ExecutePath, action, self.execute,
                goal_callback=lambda goal: (GoalResponse.REJECT if self.mode == 'reject'
                                             else GoalResponse.ACCEPT),
                cancel_callback=self.cancel,
            )

        def start_client(self):
            self.seq = PathSequencer()
            executor.add_node(self.seq)

    instance = Rig()
    instance.handles, instance.pending = [], []
    instance.route, instance.action = route, action
    try:
        yield instance
    finally:
        if instance.seq:
            instance.seq.client.destroy()
            instance.seq.destroy_node()
        if instance.server:
            instance.server.destroy()
        server_node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


def test_wait_and_execute_in_order(rig):
    rig.start_client()
    rig.spin_for()
    assert not rig.seq.done and rig.seq.index == 0 and not rig.seq.pending
    rig.start_server()
    rig.wait(lambda: len(rig.handles) == 1)
    rig.spin_for()
    assert len(rig.handles) == 1  # Never submit a second active goal.
    rig.pending[0].set_result('success')
    rig.wait(lambda: len(rig.handles) == 2)
    assert [h.request.target.point.x for h in rig.handles] == [1., 2.]
    assert [h.request.start.point.x for h in rig.handles] == [-1., 3.]
    assert [h.request.start.point.y for h in rig.handles] == [0., 4.]
    assert all(h.request.start.header.frame_id == 'world' for h in rig.handles)
    rig.pending[1].set_result('success')
    rig.wait(lambda: rig.seq.done)
    assert rig.seq.outcome == 'completed' and rig.seq.state == 'IDLE'
    assert rig.seq.route == []


@pytest.mark.parametrize('mode', ['reject', 'abort'])
def test_error_stops_later_goals(rig, mode):
    rig.mode = mode
    rig.start_server()
    rig.start_client()
    if mode == 'abort':
        rig.wait(lambda: len(rig.pending) == 1)
        rig.pending[0].set_result('abort')
    rig.wait(lambda: rig.seq.done)
    assert rig.seq.exit_code == 1 and rig.seq.outcome == 'error'
    rig.spin_for()
    assert len(rig.handles) <= 1


def test_cancel_waits_for_terminal_result(rig):
    rig.start_server()
    rig.start_client()
    rig.wait(lambda: len(rig.handles) == 1)
    rig.seq.stopping = True
    rig.wait(lambda: rig.handles[0].is_cancel_requested)
    assert not rig.seq.done
    rig.pending[0].set_result('cancel')
    rig.wait(lambda: rig.seq.done)
    assert rig.seq.outcome == 'canceled' and rig.seq.exit_code == 0
    assert len(rig.handles) == 1


def test_cancel_during_acceptance(rig):
    rig.start_server()
    rig.start_client()
    rig.wait(lambda: rig.seq.pending)
    rig.seq.stopping = True
    rig.wait(lambda: rig.handles and rig.handles[0].is_cancel_requested)
    rig.pending[0].set_result('cancel')
    rig.wait(lambda: rig.seq.done)
    assert rig.seq.outcome == 'canceled'
    assert len(rig.handles) == 1


def test_cancel_without_server(rig):
    rig.start_client()
    rig.seq.stopping = True
    rig.wait(lambda: rig.seq.done)
    assert rig.seq.outcome == 'canceled'


def test_ctrl_c_keeps_ros_alive_to_cancel(rig):
    rig.start_server()
    process = subprocess.Popen([
        'ros2', 'run', 'path_sequencer', 'path_sequencer', '--ros-args',
        '-p', f'route_file:={rig.route}', '-p', f'action_name:={rig.action}',
    ], start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        rig.wait(lambda: len(rig.handles) == 1, timeout=10)
        os.killpg(process.pid, signal.SIGINT)
        rig.wait(lambda: rig.handles[0].is_cancel_requested)
        rig.pending[0].set_result('cancel')
        rig.wait(lambda: process.poll() is not None)
        output = process.communicate()[0].decode()
        assert process.returncode == 0, output
        assert len(rig.handles) == 1
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
