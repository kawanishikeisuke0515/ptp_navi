import math
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterType
from sensor_msgs.msg import LaserScan

from lidar_self_filter.lidar_self_filter import LidarSelfFilter


@pytest.fixture
def ros():
    rclpy.init(args=['--ros-args', '-r', 'scan:=/self_filter_test/input',
                    '-r', 'scan_filtered:=/self_filter_test/output'])
    yield
    rclpy.shutdown()


def test_pubsub_and_read_only_parameters(ros):
    node = LidarSelfFilter()
    peer = Node('self_filter_test')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    received = []
    subscription = peer.create_subscription(
        LaserScan, '/self_filter_test/output', received.append, qos_profile_sensor_data)
    publisher = peer.create_publisher(
        LaserScan, '/self_filter_test/input', qos_profile_sensor_data)
    try:
        assert node.describe_parameter('x_min').read_only
        assert node.describe_parameter('x_min').type == ParameterType.PARAMETER_DOUBLE
        result = node.set_parameters([Parameter('x_min', value=-.5)])[0]
        assert not result.successful
        assert node.get_parameter('x_min').value == -.35
        scan = LaserScan(angle_min=math.pi, angle_max=math.pi,
                         range_min=.01, range_max=10., ranges=[.5])
        scan.header.frame_id = 'laser'
        deadline = time.monotonic() + 5
        while (publisher.get_subscription_count() == 0
               or subscription.get_publisher_count() == 0):
            assert time.monotonic() < deadline, 'Topic discovery timed out'
            executor.spin_once(timeout_sec=.05)
        publisher.publish(scan)
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert received, 'No filtered scan received'
        assert math.isnan(received[0].ranges[0])
        assert received[0].header == scan.header
        received.clear()
        scan.range_max = 0.
        publisher.publish(scan)
        deadline = time.monotonic() + .3
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert not received
    finally:
        peer.destroy_subscription(subscription)
        executor.shutdown()
        peer.destroy_node()
        node.destroy_node()


def test_reject_same_remapped_topics():
    rclpy.init(args=['--ros-args', '-r', 'scan:=/same', '-r', 'scan_filtered:=/same'])
    try:
        with pytest.raises(ValueError, match='must differ'):
            LidarSelfFilter()
    finally:
        rclpy.shutdown()
