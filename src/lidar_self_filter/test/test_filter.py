from copy import deepcopy
import math

import pytest
from sensor_msgs.msg import LaserScan

from lidar_self_filter.filter import FilterConfig, filter_scan


def scan_at(angle, distance):
    return LaserScan(
        angle_min=math.radians(angle), angle_max=math.radians(angle),
        angle_increment=0.01, range_min=0.01, range_max=10.0,
        ranges=[float(distance)], intensities=[12.0])


@pytest.mark.parametrize('angle,distance,removed', [
    (0, .1, False), (80, .1, False), (-80, .1, False),
    (90, .35, True), (-90, .35, True),
    (90, .351, False), (-90, .351, False),
    (135, .4, True), (-135, .4, True),
    (135, .6, False), (-135, .6, False),
    (180, .70, True), (-180, .70, True), (180, .701, False),
    (270, .35, True), (280, .1, False),
])
def test_geometry(angle, distance, removed):
    scan = scan_at(angle, distance)
    result = filter_scan(scan, FilterConfig())
    assert math.isnan(result.ranges[0]) is removed
    if not removed:
        assert result.ranges == scan.ranges


def test_margin_and_front_priority():
    config = FilterConfig(margin=.1)
    assert math.isnan(filter_scan(scan_at(180, .75), config).ranges[0])
    assert filter_scan(scan_at(0, .05), config).ranges[0] == pytest.approx(.05)
    assert filter_scan(scan_at(80, .05), config).ranges[0] == pytest.approx(.05)


def test_metadata_and_input_preserved():
    scan = scan_at(180, .5)
    scan.header.frame_id = 'laser'
    scan.header.stamp.sec = 123
    scan.time_increment = .001
    scan.scan_time = .1
    original = deepcopy(scan)
    result = filter_scan(scan, FilterConfig())
    assert math.isnan(result.ranges[0])
    result.ranges = original.ranges
    assert result == original
    assert scan == original
    result.header.frame_id = 'changed'
    assert scan.header.frame_id == 'laser'


@pytest.mark.parametrize('distance', [math.nan, math.inf, -math.inf, -.1, 0., 11.])
def test_invalid_ranges_preserved(distance):
    scan = scan_at(180, distance)
    result = filter_scan(scan, FilterConfig()).ranges[0]
    if math.isnan(distance):
        assert math.isnan(result)
    else:
        assert result == scan.ranges[0]


def test_negative_increment_and_beam_order():
    scan = LaserScan(angle_min=math.pi, angle_max=0., angle_increment=-math.pi / 2,
                     range_min=.01, range_max=10., ranges=[.5, .4, .1])
    result = filter_scan(scan, FilterConfig())
    assert math.isnan(result.ranges[0])
    assert list(result.ranges[1:]) == list(scan.ranges[1:])


def test_empty_scan():
    scan = scan_at(0, .1)
    scan.ranges = []
    assert filter_scan(scan, FilterConfig()) == scan


@pytest.mark.parametrize('values', [
    {'margin': -.01}, {'margin': math.inf}, {'x_min': .35},
    {'y_max': -.70}, {'y_min': math.nan},
    {'front_passthrough_half_angle_deg': -1.},
    {'front_passthrough_half_angle_deg': 180.},
])
def test_invalid_config(values):
    with pytest.raises(ValueError):
        FilterConfig(**values)


@pytest.mark.parametrize('field,value', [
    ('angle_min', math.nan), ('angle_max', math.inf),
    ('angle_increment', math.inf), ('range_min', -.1),
    ('range_max', 0.), ('range_max', math.inf),
])
def test_invalid_scan(field, value):
    scan = scan_at(180, .5)
    setattr(scan, field, value)
    with pytest.raises(ValueError):
        filter_scan(scan, FilterConfig())


def test_zero_increment_with_multiple_beams():
    scan = scan_at(180, .5)
    scan.angle_increment = 0.
    scan.ranges = [.5, .5]
    with pytest.raises(ValueError):
        filter_scan(scan, FilterConfig())
