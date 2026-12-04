import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import LaserScan

from lidar_obstacle_group.lidar_obstacle_group import ObstacleGroupNode


def process(ranges, angle_min, increment=.01):
    node = SimpleNamespace(
        lidar_forward_offset_m=.335, output_frame='base_link', publisher=Mock(),
        is_valid_distance=lambda d, low, high: ObstacleGroupNode.is_valid_distance(
            None, d, low, high))
    scan = LaserScan(angle_min=angle_min, angle_max=angle_min + (len(ranges)-1)*increment,
                     angle_increment=increment, range_min=.01, range_max=10., ranges=ranges)
    scan.header.frame_id = 'laser'
    scan.header.stamp.sec = 42
    ObstacleGroupNode.scan_callback(node, scan)
    result = node.publisher.publish.call_args.args[0]
    assert scan.header.frame_id == 'laser'
    assert result.header.frame_id == 'base_link'
    assert result.header.stamp == scan.header.stamp
    return result


@pytest.mark.parametrize('angle', [0., math.pi / 2, -math.pi / 2, math.pi])
def test_center_nearest_point(angle):
    ranges = [.8, .7, .6]
    result = process(ranges, angle)
    points = [(r * math.cos(angle + i * .01) + .335,
               r * math.sin(angle + i * .01)) for i, r in enumerate(ranges)]
    forward, left = min(points, key=lambda p: math.hypot(*p))
    assert len(result.groups) == 1
    assert result.groups[0].distance_m == pytest.approx(math.hypot(forward, left))
    assert result.groups[0].angle_rad == pytest.approx(math.atan2(left, forward))


def test_center_nearest_can_differ_from_laser_nearest():
    # Raw distances rise but all three belong to one group; centre-nearest is last.
    angle = 1.8
    ranges = [.5, .51, .52]
    result = process(ranges, angle, .2)
    forward = .52 * math.cos(angle + .4) + .335
    left = .52 * math.sin(angle + .4)
    assert result.groups[0].distance_m == pytest.approx(math.hypot(forward, left))
    assert result.groups[0].angle_rad == pytest.approx(math.atan2(left, forward))


def test_nan_splits_groups_and_sort_uses_center_distance():
    result = process([.5, .5, .5, math.nan, .6, .6, .6], 0., math.pi / 6)
    assert len(result.groups) == 2
    assert result.groups[0].distance_m < result.groups[1].distance_m


def test_detection_limits_stay_laser_based():
    assert not process([1.01, 1.01, 1.01], math.pi).groups
    assert not process([math.nan, math.inf, 0.], 0.).groups
    assert len(process([.9, .9, .9], 0.).groups) == 1
    assert process([.9, .9, .9], 0.).groups[0].distance_m > 1.
