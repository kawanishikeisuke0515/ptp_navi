import math
import pytest
from path_control.core import Config, Controller, track


def ready(**kwargs):
    c = Controller(Config(goal_x=2., goal_y=0., init_sample_count=2, **kwargs), 0.)
    c.receive(0., 0., 0., 0., 0.)
    c.receive(0., 0., 0., .2, .2)
    assert c.state == 'DRIVE'
    return c


def test_tracking_geometry_limits_and_overshoot():
    c = Config(2., 0.)
    assert track((0, 0), (2, 0), (0, 0, 0), c) == pytest.approx((.3, 0, 0))
    vx, vy, omega = track((0, 0), (2, 0), (0, 2, 0), c)
    assert vx > 0 and vy > 0 and math.hypot(vx, vy) == pytest.approx(.5)
    assert track((0, 0), (2, 0), (2.2, 0, 0), c)[0] == pytest.approx(-.3)
    vx, vy, omega = track((0, 0), (2, 0), (0, 0, math.pi/2), c)
    assert (vx, vy, omega) == pytest.approx((0, .3, -.3))
    c = Config(-2., -.01)
    assert track((0, 0), (-2, -.01), (0, 0, math.pi-.01), c)[2] > 0
    c = Config(2., 0., path_speed_m_s=.01)
    assert track((0, 0), (2, 0), (0, 0, 0), c)[0] == pytest.approx(.05)


def test_init_averages_only_new_samples():
    c = Controller(Config(2., 0., init_sample_count=2), 0.)
    c.receive(0., 0., 0., 0., 0.)
    for t in [.05, .1, .15]:
        assert c.tick(t) == (0., 0., 0.)
    assert len(c.samples) == 1
    c.receive(.2, 0., 0., .2, .2)
    assert c.a == pytest.approx((.1, 0.))
    assert c.tick(.21)[0] > 0


def test_timeout_stops_and_requires_new_stamp_then_reinitializes():
    c = ready()
    assert c.tick(.81) == (0., 0., 0.)
    assert c.state == 'ERROR'
    assert c.a is None
    c.receive(0., 0., 0., .2, .82)
    assert c.state == 'ERROR'
    c.receive(1., 0., 0., .9, .9)
    assert c.state == 'INIT' and len(c.samples) == 1
    c.receive(1., 0., 0., 1.1, 1.1)
    assert c.a == (1., 0.) and c.state == 'DRIVE'


def test_init_timeout_and_late_callback():
    c = Controller(Config(2., 0.), 0.)
    assert c.tick(10.) == (0., 0., 0.)
    assert c.reason == 'init_timeout'
    c.receive(0., 0., 0., 10.1, 10.1)
    assert c.state == 'INIT' and len(c.samples) == 1
    c = ready()
    c.receive(1., 0., 0., 1., 1.)
    assert c.state == 'INIT'  # Gap must not be hidden by the new input.


@pytest.mark.parametrize('offset, complete', [(0., True), (.125, True), (.126, False)])
def test_single_fresh_pose_completes_at_tolerance_boundary(offset, complete):
    c = ready(goal_tolerance_m=.125)
    c.receive(2., offset, 1., .4, .4)
    assert c.state == ('COMPLETE' if complete else 'DRIVE')
    if complete:
        assert c.tick(.41) == (0., 0., 0.)
        assert not c.receive(3., 0., 0., .5, .5)
        assert c.tick(100.) == (0., 0., 0.)
        assert c.state == 'COMPLETE'


def test_overshoot_outside_tolerance_returns_toward_goal():
    c = ready()
    c.receive(2.2, 0., 0., .4, .4)
    assert c.state == 'DRIVE'
    assert c.tick(.41)[0] < 0
    c.receive(2., 0., 0., .5, .5)
    assert c.state == 'COMPLETE'


@pytest.mark.parametrize('stamp, now', [(.2, .3), (.1, .3), (.9, .3), (.3, 1.)])
def test_invalid_or_late_goal_pose_cannot_complete(stamp, now):
    c = ready()
    c.receive(2., 0., 0., stamp, now)
    assert c.state != 'COMPLETE'
    assert c.tick(now) == (0., 0., 0.)


def test_coincident_goal_no_division():
    c = Controller(Config(0., 0., init_sample_count=1), 0.)
    c.receive(0., 0., 0., 0., 0.)
    assert c.state == 'COMPLETE'
    assert c.tick(.1) == (0., 0., 0.)


@pytest.mark.parametrize('sample', [
    (math.nan, 0., 0., .3), (0., 0., 0., .2), (0., 0., 0., 5.),
])
def test_invalid_data_stops(sample):
    c = ready()
    c.receive(*sample, .3)
    assert c.state == 'ERROR' and c.tick(.31) == (0., 0., 0.)


def test_clock_backwards():
    c = ready()
    assert c.tick(.1) == (0., 0., 0.)
    assert c.reason == 'clock_backwards'


def test_next_state_decision_does_not_apply_transition():
    c = ready()
    assert c._next_state('timer', .81) == ('ERROR', 'pose_timeout')
    assert c.state == 'DRIVE'
    assert c.a == (0., 0.)
    assert len(c.samples) == 2
    c.tick(.81)
    assert c.state == 'ERROR'
    assert c.a is None and c.samples == []


def test_external_failure_recovery_and_terminal_state():
    c = ready()
    c.fail('frame_mismatch')
    assert c.state == 'ERROR' and c.reason == 'frame_mismatch'
    assert c.a is None
    c.receive(0., 0., 0., .3, .3)
    assert c.state == 'INIT' and c.reason == ''
    assert c.init_started == .3 and len(c.samples) == 1

    c = Controller(Config(0., 0., init_sample_count=1), 0.)
    c.receive(0., 0., 0., 0., 0.)
    assert c.a == (0., 0.)
    c.receive(0., 0., 0., .2, .2)
    assert c.state == 'COMPLETE'
    c.fail('frame_mismatch')
    assert c.state == 'COMPLETE' and c.reason == ''


def test_obstacle_pause_preserves_path_and_requires_continuous_clear():
    c = ready()
    start = c.a
    c.receive_obstacle(True, .21)
    assert c.state == 'PAUSE'
    assert c.tick(.22) == (0., 0., 0.)
    for t in (.3, .5, .7):
        c.receive(1., 0., 0., t, t)
        c.receive_obstacle(False, t)
        assert c.state == 'PAUSE'
    c.receive_obstacle(True, .71)  # Detection restarts the clear interval.
    for t in (.8, 1., 1.2, 1.4, 1.6, 1.8):
        c.receive(1., 0., 0., t, t)
        c.receive_obstacle(False, t)
    assert c.state == 'DRIVE' and c.a == start
    assert c.tick(1.81)[0] > 0


def test_obstacle_gap_does_not_release_pause():
    c = ready()
    c.receive_obstacle(True, .21)
    c.receive_obstacle(False, .3)
    for t in (.4, .6, .8, 1., 1.2, 1.4):
        c.receive(1., 0., 0., t, t)
    assert c.state == 'PAUSE' and c.reason == 'obstacle_timeout'
    c.receive_obstacle(False, 1.4)
    assert c.obstacle_clear_started == 1.4 and c.state == 'PAUSE'


def test_obstacle_monitor_timeout_stops_drive_and_pose_timeout_is_error():
    c = ready()
    c.receive_obstacle(False, .21)
    for t in (.4, .6, .82):
        c.receive(1., 0., 0., t, t)
    assert c.state == 'PAUSE' and c.reason == 'obstacle_timeout'
    assert c.tick(1.43) == (0., 0., 0.)
    assert c.state == 'ERROR' and c.reason == 'pose_timeout'


@pytest.mark.parametrize('mode', ['detected', 'stale', 'clearing'])
def test_goal_during_obstacle_pause_completes(mode):
    c = ready()
    if mode == 'detected':
        c.receive_obstacle(True, .21)
        arrival = .3
    elif mode == 'clearing':
        c.receive_obstacle(False, .21)
        arrival = .3
    else:
        c.receive_obstacle(False, .21)
        c.receive(1., 0., 0., .5, .5)
        c.tick(.82)
        arrival = .83
    assert c.state == 'PAUSE'
    c.receive(2., 0., 0., arrival, arrival)
    assert c.state == 'COMPLETE' and c.reason == ''
    c.receive_obstacle(True, arrival + .01)
    assert c.tick(arrival + .02) == (0., 0., 0.)
    assert c.state == 'COMPLETE'


@pytest.mark.parametrize('positions, expected', [((0., 2.), 'COMPLETE'), ((4., 0.), 'PAUSE')])
def test_init_arrival_uses_latest_pose_not_average_despite_obstacle(positions, expected):
    c = Controller(Config(2., 0., init_sample_count=2), 0.)
    c.receive_obstacle(True, 0.)
    c.receive(positions[0], 0., 0., .1, .1)
    assert c.state == 'INIT'
    c.receive(positions[1], 0., 0., .2, .2)
    assert c.state == expected
    assert c.a == (sum(positions) / 2, 0.)
    assert c.tick(.21) == (0., 0., 0.)


def test_obstacle_during_init_blocks_start_and_keeps_initial_average():
    c = Controller(Config(2., 0., init_sample_count=2), 0.)
    c.receive_obstacle(True, 0.)
    c.receive(0., 0., 0., .1, .1)
    c.receive(.2, 0., 0., .2, .2)
    assert c.state == 'PAUSE' and c.a == pytest.approx((.1, 0.))


@pytest.mark.parametrize('kwargs', [
    {'goal_x': math.nan}, {'control_rate_hz': 0.}, {'init_sample_count': 2.5},
    {'min_linear_speed_m_s': 1.}, {'goal_tolerance_m': -1.},
])
def test_invalid_config(kwargs):
    params = dict(goal_x=2., goal_y=0.)
    params.update(kwargs)
    with pytest.raises(ValueError):
        Config(**params)


@pytest.mark.parametrize('angle, sign', [(math.pi/2, 1), (-math.pi/2, -1)])
def test_repulsion_command_coordinates_and_final_limit(angle, sign):
    config = Config(2., 0., path_speed_m_s=.2, max_linear_speed_m_s=.2)
    vx, vy, _ = track((0, 0), (2, 0), (0, 0, 0), config, (.3, angle))
    assert vy * sign > 0
    assert math.hypot(vx, vy) == pytest.approx(.2)


def test_repulsion_balance_slowdown_and_unbounded_force_before_final_limit():
    config = Config(2., 0., path_speed_m_s=.2, max_linear_speed_m_s=.2)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (.5, 0))[0] == pytest.approx(0., abs=1e-12)
    r = math.sqrt(.05 / .19)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (r, 0))[0] == pytest.approx(.01)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (.3, 0))[0] == pytest.approx(-.2)


def test_nearest_group_empty_result_and_independent_bool_stop():
    c = ready(path_speed_m_s=.2, max_linear_speed_m_s=.2)
    c.receive_obstacle_groups([(.7, 1.), (.5, 0.)], .21, .21)
    assert c.tick(.22)[0] == pytest.approx(0., abs=1e-12)
    c.receive_obstacle_groups([], .23, .23)
    assert c.tick(.24)[0] == pytest.approx(.2)
    c.receive_obstacle(True, .25)
    c.receive_obstacle_groups([], .26, .26)
    assert c.state == 'PAUSE' and c.tick(.27) == (0., 0., 0.)


@pytest.mark.parametrize('yaw', [0., math.pi / 2])
def test_obstacle_disables_cross_track_correction_and_clear_restores_it(yaw):
    c = ready()
    c.receive(0., .2, yaw, .21, .21)
    without_obstacle = c.tick(.22)
    c.receive_obstacle_groups([(.7, .4)], .23, .23)
    avoiding = c.tick(.24)
    # An offset pose must produce the same command as an on-path pose in avoidance.
    assert avoiding == pytest.approx(
        track(c.a, (2., 0.), (0., 0., yaw), c.c, (.7, .4)))
    assert avoiding[2] == pytest.approx(without_obstacle[2])
    c.receive_obstacle_groups([], .25, .25)
    assert c.tick(.26) == pytest.approx(without_obstacle)
    assert c.tick(.26)[:2] != pytest.approx(
        track(c.a, (2., 0.), (0., 0., yaw), c.c)[:2])


def test_group_timeout_including_empty_messages_and_recovery():
    c = ready()
    c.receive_obstacle_groups([], .21, .21)
    for t in (.4, .6, .8):
        c.receive(0., 0., 0., t, t)
    assert c.tick(.82) == (0., 0., 0.)
    assert c.reason == 'obstacle_groups_timeout'
    c.receive_obstacle_groups([], .83, .83)
    c.receive(0., 0., 0., .84, .84)
    c.receive(0., 0., 0., .85, .85)
    assert c.state == 'DRIVE'


@pytest.mark.parametrize('groups,stamp,reason', [
    ([(0., 0.)], .3, 'invalid_obstacle_group'),
    ([(math.nan, 0.)], .3, 'invalid_obstacle_group'),
    ([(.5, math.inf)], .3, 'invalid_obstacle_group'),
    ([], 1., 'obstacle_groups_timestamp'),
    ([], -.5, 'obstacle_groups_timestamp'),
    ([], .21, 'obstacle_groups_timestamp'),
])
def test_invalid_group_input_stops(groups, stamp, reason):
    c = ready()
    c.receive_obstacle_groups([(.5, 0.)], .21, .21)
    c.receive_obstacle_groups(groups, stamp, .3)
    assert c.state == 'ERROR' and c.reason == reason
    assert c.tick(.31) == (0., 0., 0.)


def test_repulsion_gain_and_exponent_are_configurable():
    config = Config(2., 0., path_speed_m_s=.2, obstacle_repulsion_gain=.1,
                    obstacle_repulsion_exponent=1.)
    assert track((0, 0), (2, 0), (0, 0, 0), config, (.5, 0))[0] == pytest.approx(0.)


def test_invalid_groups_require_valid_groups_before_motion_can_resume():
    c = ready()
    c.receive_obstacle_groups([(.5, 0.)], .21, .21)
    c.receive_obstacle_groups([(0., 0.)], .22, .22)
    for t in (.3, .4, .5):
        c.receive(0., 0., 0., t, t)
        assert c.tick(t) == (0., 0., 0.)
    c.receive_obstacle_groups([], .51, .51)
    c.receive(0., 0., 0., .52, .52)
    c.receive(0., 0., 0., .53, .53)
    assert c.state == 'DRIVE'
