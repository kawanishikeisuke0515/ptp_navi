import math
import pytest
from path_control.core import Config, Controller, track


def active(config, now, goal=(2., 0.)):
    controller = Controller(config, now)
    controller.start_goal((0., 0.), goal)
    return controller


def ready(**kwargs):
    c = active(Config(**kwargs), 0.0, goal=(2.0, 0.0))
    c.receive(0.0, 0.0, 0.0, 0.0, 0.0)
    c.receive(0.0, 0.0, 0.0, 0.2, 0.2)
    assert c.state == 'DRIVE'
    return c


def test_tracking_geometry_limits_and_overshoot():
    c = Config(path_speed_m_s=0.3, max_linear_speed_m_s=0.5, cross_track_gain=1.0, heading_gain=1.0, max_angular_speed_rad_s=0.3)
    assert track((0, 0), (2, 0), (0, 0, 0), c) == pytest.approx((0.3, 0, 0))
    vx, vy, omega = track((0, 0), (2, 0), (0, 2, 0), c)
    assert vx > 0 and vy > 0 and (math.hypot(vx, vy) == pytest.approx(0.5))
    assert track((0, 0), (2, 0), (2.2, 0, 0), c)[0] == pytest.approx(-0.3)
    vx, vy, omega = track((0, 0), (2, 0), (0, 0, math.pi / 2), c)
    assert (vx, vy, omega) == pytest.approx((0, 0.3, -0.3))
    c = Config()
    assert track((0, 0), (-2, -0.01), (0, 0, math.pi - 0.01), c)[2] > 0
    c = Config(path_speed_m_s=0.01)
    assert track((0, 0), (2, 0), (0, 0, 0), c)[0] == pytest.approx(0.05)


def test_explicit_start_is_fixed_and_used_for_cross_track():
    c = Controller(Config(), 0.)
    c.receive(1., 1., 0., 0., 0.)
    c.start_goal((0., 0.), (2., 0.))
    for t in (.05, .1, .15):
        assert c.tick(t) == (0., 0., 0.)
        assert c.state == 'IDLE'
    with pytest.raises(RuntimeError):
        c.start_goal((1., 1.), (3., 1.))
    c.receive(1., 1., 0., .2, .2)
    assert c.state == 'DRIVE' and c.a == (0., 0.)
    assert c.tick(.21)[1] > 0
    c.receive(1.2, .5, 0., .3, .3)
    assert c.a == (0., 0.)


def test_pose_loss_keeps_last_pose_and_path():
    c = ready()
    command, start = (c.tick(0.21), c.a)
    assert c.tick(3600.0) == command
    assert c.state == 'DRIVE' and c.a == start
    c.receive(1.0, 0.0, 0.0, 0.3, 3601.0)
    assert c.state == 'DRIVE' and c.pose[0] == 1.0 and (c.a == start)


def test_idle_waits_without_pose_then_starts_after_one_pose():
    c = active(Config(), 0.)
    for now in (10., 60., 3600.):
        assert c.tick(now) == (0., 0., 0.)
        assert c.state == 'IDLE' and c.goal == (2., 0.)
    c.receive(0., 0., 0., 3600.1, 3600.1)
    assert c.state == 'DRIVE'


def test_degenerate_path_errors_only_if_actual_pose_is_outside_goal():
    c = Controller(Config(), 0.)
    c.start_goal((2., 0.), (2., 0.))
    c.receive(0., 0., 0., .1, .1)
    assert c.state == 'ERROR' and c.result == ('ERROR', 'degenerate_path')


def test_delayed_goal_pose_can_complete():
    c = ready()
    c.receive(2.0, 0.0, 0.0, 0.3, 3600.0)
    assert c.state == 'COMPLETE'

@pytest.mark.parametrize('offset, complete', [(0.0, True), (0.125, True), (0.126, False)])

def test_single_fresh_pose_completes_at_tolerance_boundary(offset, complete):
    c = ready(goal_tolerance_m=0.125)
    c.receive(2.0, offset, 1.0, 0.4, 0.4)
    assert c.state == ('COMPLETE' if complete else 'DRIVE')
    if complete:
        assert c.tick(0.41) == (0.0, 0.0, 0.0)
        assert not c.receive(3.0, 0.0, 0.0, 0.5, 0.5)
        assert c.tick(100.0) == (0.0, 0.0, 0.0)
        assert c.state == 'COMPLETE'


def test_overshoot_outside_tolerance_returns_toward_goal():
    c = ready()
    c.receive(2.2, 0.0, 0.0, 0.4, 0.4)
    assert c.state == 'DRIVE'
    assert c.tick(0.41)[0] < 0
    c.receive(2.0, 0.0, 0.0, 0.5, 0.5)
    assert c.state == 'COMPLETE'

@pytest.mark.parametrize('stamp, now', [(0.2, 0.3), (0.1, 0.3), (0.9, 0.3)])

def test_invalid_goal_pose_cannot_complete(stamp, now):
    c = ready()
    c.receive(2.0, 0.0, 0.0, stamp, now)
    assert c.state != 'COMPLETE'
    assert c.tick(now) == (0.0, 0.0, 0.0)


def test_coincident_goal_no_division():
    c = active(Config(), 0.0, goal=(0.0, 0.0))
    c.receive(0.0, 0.0, 0.0, 0.0, 0.0)
    assert c.state == 'COMPLETE'
    assert c.tick(0.1) == (0.0, 0.0, 0.0)

@pytest.mark.parametrize('sample', [(math.nan, 0.0, 0.0, 0.3), (0.0, 0.0, 0.0, 0.2), (0.0, 0.0, 0.0, 5.0)])

def test_invalid_data_stops(sample):
    c = ready()
    c.receive(*sample, 0.3)
    assert c.state == 'ERROR' and c.tick(0.31) == (0.0, 0.0, 0.0)


def test_clock_backwards():
    c = ready()
    assert c.tick(0.1) == (0.0, 0.0, 0.0)
    assert c.reason == 'clock_backwards'


def test_next_state_decision_does_not_apply_transition():
    c = ready()
    assert c._next_state('failure', reason='frame_mismatch') == ('ERROR', 'frame_mismatch')
    assert c.state == 'DRIVE'
    assert c.a == (0.0, 0.0)
    c.fail('frame_mismatch')
    assert c.state == 'ERROR'
    assert c.a is None


def test_external_failure_aborts_until_next_goal_and_terminal_state():
    c = ready()
    c.fail('frame_mismatch')
    assert c.state == 'ERROR' and c.a is None
    c.receive(0., 0., 0., .3, .3)
    assert c.state == 'ERROR'
    c.idle()
    c.start_goal((0., 0.), (2., 0.))
    c.receive(0., 0., 0., .4, .4)
    c.receive(0., 0., 0., .5, .5)
    assert c.state == 'DRIVE'
    c.receive(2., 0., 0., .6, .6)
    c.fail('frame_mismatch')
    assert c.state == 'COMPLETE'



def test_obstacle_pause_preserves_path_and_requires_continuous_clear():
    c = ready()
    start = c.a
    c.receive_obstacle(True, 0.21)
    assert c.state == 'PAUSE'
    assert c.tick(0.22) == (0.0, 0.0, 0.0)
    for t in (0.3, 0.5, 0.7):
        c.receive(1.0, 0.0, 0.0, t, t)
        c.receive_obstacle(False, t)
        assert c.state == 'PAUSE'
    c.receive_obstacle(True, 0.71)
    for t in (0.8, 1.0, 1.2, 1.4, 1.6, 1.8):
        c.receive(1.0, 0.0, 0.0, t, t)
        c.receive_obstacle(False, t)
    assert c.state == 'DRIVE' and c.a == start
    assert c.tick(1.81)[0] > 0


def test_clear_gap_keeps_clear_start_and_requires_new_false_to_resume():
    c = ready()
    c.receive_obstacle(True, 0.21)
    c.receive_obstacle(False, 0.3)
    assert c.tick(3600.0) == (0.0, 0.0, 0.0)
    assert c.state == 'PAUSE'
    c.receive_obstacle(False, 3601.0)
    assert c.obstacle_clear_started == 0.3 and c.state == 'DRIVE'


def test_bool_loss_holds_last_clear_or_detected_value():
    c = ready()
    c.receive_obstacle(False, 0.21)
    c.receive_obstacle(False, 1.3)
    assert c.tick(3600.0)[0] > 0 and c.state == 'DRIVE'
    c.receive_obstacle(True, 3601.0)
    assert c.tick(7200.0) == (0.0, 0.0, 0.0) and c.state == 'PAUSE'

@pytest.mark.parametrize('mode', ['detected', 'clearing'])

def test_goal_during_obstacle_pause_completes(mode):
    c = ready()
    if mode == 'detected':
        c.receive_obstacle(True, 0.21)
        arrival = 0.3
    elif mode == 'clearing':
        c.receive_obstacle(False, 0.21)
        arrival = 0.3
    assert c.state == 'PAUSE'
    c.receive(2.0, 0.0, 0.0, arrival, arrival)
    assert c.state == 'COMPLETE' and c.reason == ''
    c.receive_obstacle(True, arrival + 0.01)
    assert c.tick(arrival + 0.02) == (0.0, 0.0, 0.0)
    assert c.state == 'COMPLETE'

@pytest.mark.parametrize('position, expected', [(2., 'COMPLETE'), (0., 'PAUSE')])

def test_first_pose_arrival_uses_actual_position_despite_obstacle(position, expected):
    c = active(Config(), 0., goal=(2., 0.))
    c.receive_obstacle(True, 0.)
    assert c.state == 'IDLE'
    c.receive(position, 0., 0., .1, .1)
    assert c.state == expected and c.a == (0., 0.)
    assert c.tick(.21) == (0., 0., 0.)


def test_obstacle_while_waiting_blocks_drive_and_keeps_specified_start():
    c = active(Config(), 0.)
    c.receive_obstacle(True, 0.)
    c.receive_obstacle(False, .1)
    c.receive_obstacle(False, 1.2)
    assert c.state == 'IDLE'  # Clearing alone cannot start a run.
    c.receive_obstacle(True, 1.3)
    c.receive(.2, 0., 0., 1.4, 1.4)
    assert c.state == 'PAUSE' and c.a == (0., 0.)


@pytest.mark.parametrize('kwargs', [{'path_speed_m_s': math.nan}, {'control_rate_hz': 0.0}, {'min_linear_speed_m_s': 1.0}, {'goal_tolerance_m': -1.0}])

def test_invalid_config(kwargs):
    params = dict()
    params.update(kwargs)
    with pytest.raises(ValueError):
        Config(**params)

@pytest.mark.parametrize('angle, sign', [(math.pi / 2, 1), (-math.pi / 2, -1)])

def test_repulsion_command_coordinates_and_final_limit(angle, sign):
    config = Config(path_speed_m_s=0.2, max_linear_speed_m_s=0.2, obstacle_repulsion_gain=0.05)
    vx, vy, _ = track((0, 0), (2, 0), (0, 0, 0), config, (0.3, angle))
    assert vy * sign > 0
    assert math.hypot(vx, vy) == pytest.approx(0.2)


def test_frontal_avoidance_keeps_side_component_and_limits_combined_speed():
    config = Config(path_speed_m_s=0.2, max_linear_speed_m_s=0.2, obstacle_repulsion_gain=0.05)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (0.5, 0)) == pytest.approx((0.0, -0.2, 0.0))
    slow = Config(path_speed_m_s=0.2, max_linear_speed_m_s=0.2, min_linear_speed_m_s=0.19, obstacle_repulsion_gain=0.05)
    assert track((0, 0), (2, 0), (0, 0, 0), slow, (1.0, 0)) == pytest.approx((0.15, -0.07, 0.0))
    raw_x, raw_y = (0.2 - 0.05 / 0.3 ** 2, -0.07 / 0.3 ** 2)
    size = math.hypot(raw_x, raw_y)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (0.3, 0)) == pytest.approx((0.2 * raw_x / size, 0.2 * raw_y / size, 0.0))


def test_nearest_group_empty_result_and_independent_bool_stop():
    c = ready(path_speed_m_s=0.2, max_linear_speed_m_s=0.2, obstacle_repulsion_gain=0.05)
    c.receive_obstacle_groups([(0.7, 1.0), (0.5, 0.0)], 0.21, 0.21)
    assert c.tick(0.22)[0] == pytest.approx(0.0, abs=1e-12)
    c.receive_obstacle_groups([], 0.23, 0.23)
    assert c.tick(0.24)[0] == pytest.approx(0.2)
    c.receive_obstacle(True, 0.25)
    c.receive_obstacle_groups([], 0.26, 0.26)
    assert c.state == 'PAUSE' and c.tick(0.27) == (0.0, 0.0, 0.0)

@pytest.mark.parametrize('yaw', [0.0, math.pi / 2])

def test_obstacle_keeps_cross_track_correction_and_clear_removes_avoidance(yaw):
    c = ready(max_linear_speed_m_s=2.0)
    c.receive(0.0, 0.2, yaw, 0.21, 0.21)
    without_obstacle = c.tick(0.22)
    c.receive_obstacle_groups([(0.7, 0.4)], 0.23, 0.23)
    avoiding = c.tick(0.24)
    on_path = track(c.a, (2.0, 0.0), (0.0, 0.0, yaw), c.c, (0.7, 0.4))
    expected_delta = (-0.06 * math.sin(yaw), 0.06 * math.cos(yaw))
    assert tuple((avoiding[i] - on_path[i] for i in (0, 1))) == pytest.approx(expected_delta)
    assert avoiding[2] == pytest.approx(without_obstacle[2])
    c.receive_obstacle_groups([], 0.25, 0.25)
    assert c.tick(0.26) == pytest.approx(without_obstacle)
    assert c.tick(0.26)[:2] != pytest.approx(track(c.a, (2.0, 0.0), (0.0, 0.0, yaw), c.c)[:2])

@pytest.mark.parametrize('groups', [[], [(0.5, 0.3)]])

def test_group_loss_holds_last_empty_or_nonempty_result(groups):
    c = ready()
    c.receive_obstacle_groups(groups, 0.21, 0.21)
    command = c.tick(0.22)
    assert c.tick(3600.0) == command and c.state == 'DRIVE'
    c.receive_obstacle_groups([(0.7, 0.1)], 0.3, 3601.0)
    assert c.nearest_obstacle == (0.7, 0.1) and c.state == 'DRIVE'

@pytest.mark.parametrize('groups,stamp,reason', [([(0.0, 0.0)], 0.3, 'invalid_obstacle_group'), ([(math.nan, 0.0)], 0.3, 'invalid_obstacle_group'), ([(0.5, math.inf)], 0.3, 'invalid_obstacle_group'), ([], 1.0, 'obstacle_groups_timestamp'), ([], -0.5, 'obstacle_groups_timestamp'), ([], 0.21, 'obstacle_groups_timestamp')])

def test_invalid_group_input_stops(groups, stamp, reason):
    c = ready()
    c.receive_obstacle_groups([(0.5, 0.0)], 0.21, 0.21)
    c.receive_obstacle_groups(groups, stamp, 0.3)
    assert c.state == 'ERROR' and c.reason == reason
    assert c.tick(0.31) == (0.0, 0.0, 0.0)


def test_repulsion_gain_and_exponent_are_configurable():
    config = Config(path_speed_m_s=0.2, obstacle_repulsion_gain=0.1, obstacle_repulsion_exponent=1.0)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (0.5, 0))[0] == pytest.approx(0.0)


def test_invalid_groups_require_valid_groups_before_motion_can_resume():
    c = ready()
    c.receive_obstacle_groups([(0.5, 0.0)], 0.21, 0.21)
    c.receive_obstacle_groups([(0.0, 0.0)], 0.22, 0.22)
    for t in (0.3, 0.4, 0.5):
        c.receive(0.0, 0.0, 0.0, t, t)
        assert c.tick(t) == (0.0, 0.0, 0.0)
    c.receive_obstacle_groups([], 0.51, 0.51)
    assert c.state == 'ERROR'
    c.idle()
    c.start_goal((0., 0.), (2., 0.))
    c.receive(0.0, 0.0, 0.0, 0.52, 0.52)
    c.receive(0.0, 0.0, 0.0, 0.53, 0.53)
    assert c.state == 'DRIVE'


@pytest.mark.parametrize('state', ['IDLE', 'DRIVE', 'PAUSE'])
def test_cancel_freezes_result_without_canceling_state(state):
    c = Controller(Config(), 0.)
    c.receive(0., 0., 0., .1, .1)
    c.fail('frame_mismatch')
    assert c.state == 'IDLE' and c.goal is None and c.result is None
    c.start_goal((0., 0.), (2., 0.))
    if state != 'IDLE':
        c.receive(0., 0., 0., .2, .2)
    if state == 'PAUSE':
        c.receive_obstacle(True, .3)
    assert c.state == state and c.cancel()
    assert not c.cancel()
    c.receive(2., 0., 0., .4, .4)
    c.fail('invalid_quaternion')
    assert c.state == 'IDLE' and c.tick(.5) == (0., 0., 0.)
    assert c.result == ('CANCELED', 'client_cancel')
    with pytest.raises(RuntimeError):
        c.start_goal((0., 0.), (3., 0.))
    c.idle()
    c.start_goal((1., 0.), (3., 0.))
    c.receive(0., 0., 0., .6, .6)
    assert c.a == (1., 0.) and c.goal == (3., 0.)


def test_failure_while_waiting_aborts_and_success_rejects_late_cancel():
    c = active(Config(), 0.)
    c.fail('invalid_quaternion')
    assert c.result == ('ERROR', 'invalid_quaternion') and not c.cancel()
    c.idle()
    c.start_goal((0., 0.), (2., 0.))
    c.receive(2., 0., 0., .1, .1)
    assert c.result == ('COMPLETE', 'goal_reached') and not c.cancel()
    c.fail('frame_mismatch')
    assert c.result == ('COMPLETE', 'goal_reached')
