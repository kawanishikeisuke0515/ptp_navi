import pytest

from path_sequencer.core import load_route


def test_route_order(tmp_path):
    path = tmp_path / 'route.yaml'
    path.write_text('frame_id: world\nstart: {x: 0, y: 0}\ntargets:\n  - {x: 2, y: 1}\n  - {x: -1, y: 0}\n')
    assert load_route(path, 'world') == [(0., 0.), (2., 1.), (-1., 0.)]


@pytest.mark.parametrize('contents', [
    'frame_id: world\ntargets: [{x: 1, y: 0}]',
    'frame_id: world\nstart: {x: .nan, y: 0}\ntargets: [{x: 1, y: 0}]',
    'frame_id: world\nstart: {x: true, y: 0}\ntargets: [{x: 1, y: 0}]',
    '[]', 'frame_id: other\ntargets: [{x: 0, y: 0}]',
    'frame_id: world\nstart: {x: 0, y: 0}\ntargets: []', 'frame_id: world\nstart: {x: 0, y: 0}\ntargets: [{x: 1}]',
    'frame_id: world\nstart: {x: 0, y: 0}\ntargets: [{x: true, y: 0}]',
    'frame_id: world\nstart: {x: 0, y: 0}\ntargets: [{x: .nan, y: 0}]',
    'frame_id: world\nstart: {x: 0, y: 0}\ntargets: [{x: .inf, y: 0}]',
    'frame_id: world\nstart: {x: 0, y: 0}\ntargets: [{x: "1", y: 0}]',
    'frame_id: world\nstart: {x: 0, y: 0}\ntargets: [{x: 1, y: 0}, {x: 2}]',
])
def test_invalid_route(tmp_path, contents):
    path = tmp_path / 'route.yaml'
    path.write_text(contents)
    with pytest.raises(ValueError):
        load_route(path, 'world')
