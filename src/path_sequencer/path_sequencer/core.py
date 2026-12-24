"""Validate every segment before any goal can be sent."""
import math

import yaml


def _point(value, label):
    if not isinstance(value, dict) or set(value) != {'x', 'y'}:
        raise ValueError(f'{label}: specify exactly x and y')
    point = []
    for axis in ('x', 'y'):
        number = value[axis]
        try:
            valid = type(number) in (int, float) and math.isfinite(number)
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError(f'{label}: {axis} must be a finite number')
        point.append(float(number))
    return tuple(point)


def load_route(path, world_frame):
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError('YAML must contain a mapping')
    if data.get('frame_id') != world_frame:
        raise ValueError(f'frame_id must be {world_frame!r}')
    if 'start' in data or 'targets' in data:
        raise ValueError('use segments with explicit start and target for every segment')
    segments = data.get('segments')
    if not isinstance(segments, list) or not segments:
        raise ValueError('segments must be a nonempty list')
    route = []
    for index, segment in enumerate(segments, 1):
        if not isinstance(segment, dict) or set(segment) != {'start', 'target'}:
            raise ValueError(f'segment {index}: specify exactly start and target')
        route.append(tuple(_point(segment[key], f'segment {index} {key}')
                           for key in ('start', 'target')))
    return route
