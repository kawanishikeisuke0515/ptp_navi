import pytest
import yaml

from path_sequencer.core import load_route


def test_route_order_preserves_independent_starts(tmp_path):
    path = tmp_path / 'route.yaml'
    path.write_text('frame_id: world\nsegments:\n  - start: {x: 0, y: 0}\n    target: {x: 2, y: 1}\n  - start: {x: 3, y: 4}\n    target: {x: -1, y: 0}\n')
    assert load_route(path, 'world') == [
        ((0., 0.), (2., 1.)), ((3., 4.), (-1., 0.))]


@pytest.mark.parametrize('data', [
    [], {}, {'frame_id': 'other', 'segments': []},
    {'frame_id': 'world', 'segments': []},
    {'frame_id': 'world', 'segments': {}},
    {'frame_id': 'world', 'start': {'x': 0, 'y': 0},
     'targets': [{'x': 1, 'y': 0}]},
    {'frame_id': 'world', 'segments': [None]},
    {'frame_id': 'world', 'segments': [{'target': {'x': 1, 'y': 0}}]},
    {'frame_id': 'world', 'segments': [{'start': {'x': 0, 'y': 0}}]},
])
def test_invalid_route(tmp_path, data):
    path = tmp_path / 'route.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_route(path, 'world')


@pytest.mark.parametrize('endpoint', ['start', 'target'])
@pytest.mark.parametrize('point', [None, {'x': 1}, {'x': True, 'y': 0},
                                   {'x': 0, 'y': float('nan')},
                                   {'x': float('inf'), 'y': 0},
                                   {'x': '1', 'y': 0},
                                   {'x': 1, 'y': 0, 'z': 0}])
def test_invalid_later_segment_rejects_entire_route(tmp_path, endpoint, point):
    first = {'start': {'x': 0, 'y': 0}, 'target': {'x': 1, 'y': 0}}
    later = {'start': {'x': 1, 'y': 0}, 'target': {'x': 2, 'y': 0}}
    later[endpoint] = point
    path = tmp_path / 'route.yaml'
    path.write_text(yaml.safe_dump({'frame_id': 'world', 'segments': [first, later]}))
    with pytest.raises(ValueError, match=f'segment 2 {endpoint}'):
        load_route(path, 'world')
