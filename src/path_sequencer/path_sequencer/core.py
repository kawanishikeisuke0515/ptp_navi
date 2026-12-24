"""Validate a complete route before any goal can be sent."""
import math

import yaml


def load_route(path, world_frame):
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError('YAML must contain a mapping')
    if data.get('frame_id') != world_frame:
        raise ValueError(f'frame_id must be {world_frame!r}')
    targets = data.get('targets')
    if not isinstance(targets, list) or not targets:
        raise ValueError('targets must be a nonempty list')
    route = []
    for index, target in enumerate([data.get('start'), *targets]):
        label = 'start' if index == 0 else f'target {index}'
        if not isinstance(target, dict) or set(target) != {'x', 'y'}:
            raise ValueError(f'{label}: specify exactly x and y')
        point = []
        for axis in ('x', 'y'):
            value = target[axis]
            try:
                valid = type(value) in (int, float) and math.isfinite(value)
            except OverflowError:
                valid = False
            if not valid:
                raise ValueError(f'{label}: {axis} must be a finite number')
            point.append(float(value))
        route.append(tuple(point))
    return route
