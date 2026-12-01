from types import SimpleNamespace
from unittest.mock import Mock
import math

import pytest
from lidar_obstacle_detector.obstacle_detector import ScanSubscriber


@pytest.mark.parametrize('ranges,expected', [
    ([.1], True), ([.099], True), ([.101, .2], False),
    ([0., -1., math.nan, math.inf], False), ([], False),
    ([.04], False),
])
def test_radial_distance_and_validity(ranges, expected):
    node = SimpleNamespace(stop_distance=.1, obstacle_publisher=Mock())
    # No angle information is needed: all valid scan directions are monitored.
    scan = SimpleNamespace(ranges=ranges, range_min=.05, range_max=10.)
    ScanSubscriber.scan_callback(node, scan)
    assert node.obstacle_publisher.publish.call_args.args[0].data is expected


def test_laserscan_float32_stop_boundary():
    from sensor_msgs.msg import LaserScan
    scan = LaserScan(range_min=.05, range_max=10., ranges=[.1])
    node = SimpleNamespace(stop_distance=.1, obstacle_publisher=Mock())
    ScanSubscriber.scan_callback(node, scan)
    assert node.obstacle_publisher.publish.call_args.args[0].data is True
