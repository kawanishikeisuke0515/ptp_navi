"""Geometry uses x left and y forward, independently of ROS frame axes."""
from copy import deepcopy
from dataclasses import dataclass
import math


# Covers float32 LaserScan quantization near the configured boundaries (metres/radians).
BOUNDARY_EPSILON = 1e-7


@dataclass(frozen=True)
class FilterConfig:
    x_min: float = -0.35
    x_max: float = 0.35
    y_min: float = -0.70
    y_max: float = 0.05
    margin: float = 0.0
    front_passthrough_half_angle_deg: float = 80.0

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError('All filter parameters must be finite')
        if not self.x_min < self.x_max or not self.y_min < self.y_max:
            raise ValueError('Rectangle minimum must be less than maximum')
        if self.margin < 0:
            raise ValueError('margin must be nonnegative')
        if not 0 <= self.front_passthrough_half_angle_deg < 180:
            raise ValueError('Front half angle must be in [0, 180) degrees')
        if not all(math.isfinite(value) for value in (
                self.x_min - self.margin, self.x_max + self.margin,
                self.y_min - self.margin, self.y_max + self.margin)):
            raise ValueError('Expanded rectangle must be finite')


def filter_scan(scan, config):
    """Return an independent scan copy, or raise ValueError for invalid metadata."""
    if not all(math.isfinite(value) for value in (
            scan.angle_min, scan.angle_max, scan.angle_increment,
            scan.range_min, scan.range_max)):
        raise ValueError('Scan angle and range metadata must be finite')
    if not 0 <= scan.range_min < scan.range_max:
        raise ValueError('Scan range limits must satisfy 0 <= min < max')
    if len(scan.ranges) > 1 and scan.angle_increment == 0:
        raise ValueError('Multiple beams require a nonzero angle increment')
    if scan.ranges and not math.isfinite(
            scan.angle_min + (len(scan.ranges) - 1) * scan.angle_increment):
        raise ValueError('Computed beam angle must be finite')

    output = deepcopy(scan)
    half_angle = math.radians(config.front_passthrough_half_angle_deg)
    eps = BOUNDARY_EPSILON
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if abs(angle) <= half_angle + eps:
            continue
        x = distance * math.sin(angle)
        y = distance * math.cos(angle)
        if (config.x_min - config.margin - eps <= x <= config.x_max + config.margin + eps
                and config.y_min - config.margin - eps <= y <= config.y_max + config.margin + eps):
            output.ranges[i] = math.nan
    return output
