"""Straight path tracking and state transitions, independent of ROS."""
from dataclasses import dataclass, fields
import math


@dataclass(frozen=True)
class Config:
    control_rate_hz: float = 20.0
    path_speed_m_s: float = 0.15
    min_linear_speed_m_s: float = 0.05
    max_linear_speed_m_s: float = 0.15
    cross_track_gain: float = 0.3
    heading_gain: float = 2.0
    max_angular_speed_rad_s: float = 0.4
    goal_tolerance_m: float = 0.15
    obstacle_repulsion_gain: float = 0.12
    obstacle_repulsion_exponent: float = 2.0
    obstacle_clear_sec: float = 1.0

    def __post_init__(self):
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(value, bool) or not math.isfinite(value):
                raise ValueError(f'{f.name} must be finite')
            if value <= 0:
                raise ValueError(f'{f.name} must be positive')
        if self.min_linear_speed_m_s > self.max_linear_speed_m_s:
            raise ValueError('minimum speed exceeds maximum')


def track(a, goal, pose, c, obstacle=None):
    dx, dy = goal[0] - a[0], goal[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return (0., 0., 0.)
    tx, ty = dx / length, dy / length
    x, y, yaw = pose
    cross = (x - a[0]) * -ty + (y - a[1]) * tx
    remaining = (goal[0] - x) * tx + (goal[1] - y) * ty
    speed = c.path_speed_m_s if remaining >= 0 else -c.path_speed_m_s
    # Keep cross-track correction while adding obstacle avoidance.
    correction = c.cross_track_gain * cross
    vx = speed * tx + correction * ty
    vy = speed * ty - correction * tx
    # Preserve the existing command coordinate convention.
    vx, vy = (math.cos(yaw) * vx + math.sin(yaw) * vy,
              math.sin(yaw) * vx - math.cos(yaw) * vy)
    if obstacle is not None:
        distance, angle = obstacle
        force_vertical = c.obstacle_repulsion_gain / distance ** c.obstacle_repulsion_exponent
        force_side = 0.07 / distance ** c.obstacle_repulsion_exponent
        vx -= force_vertical * math.cos(angle) + force_side * math.sin(angle)
        vy += force_vertical * math.sin(angle) - force_side * math.cos(angle)
    size = math.hypot(vx, vy)
    if size:
        # No minimum-speed boost while an obstacle is contributing repulsion.
        minimum = c.min_linear_speed_m_s if obstacle is None else 0.
        scale = min(c.max_linear_speed_m_s, max(minimum, size)) / size
        vx, vy = vx * scale, vy * scale
    error = math.atan2(math.sin(math.atan2(dy, dx) - yaw),
                       math.cos(math.atan2(dy, dx) - yaw))
    omega = max(-c.max_angular_speed_rad_s,
                min(c.max_angular_speed_rad_s, c.heading_gain * error))
    return vx, vy, omega


class Controller:
    def __init__(self, config, now):
        self.c = config
        self.state = 'IDLE'
        self.reason = ''
        self.goal = None
        self.result = None
        self.a = None
        self.pose = None
        self.stamp = None
        self.last_now = now
        self.nearest_obstacle = None
        self.groups_stamp = None
        self.groups_error = None
        self.obstacle_detected = False
        self.obstacle_clear_started = None

    def start_goal(self, start, goal):
        """Store a fixed segment, waiting in IDLE for a new valid pose."""
        if self.goal is not None or self.state != 'IDLE' or self.result is not None:
            raise RuntimeError('a goal is already active')
        if len(start) != 2 or len(goal) != 2 or not all(
                math.isfinite(v) for v in (*start, *goal)):
            raise ValueError('start and goal must be finite planar coordinates')
        self.a, self.goal = tuple(start), tuple(goal)
        self.reason = ''

    def cancel(self):
        if self.goal is not None and self.result is None:
            self.result = ('CANCELED', 'client_cancel')
            self.state, self.reason = 'IDLE', ''
            return True
        return False

    def idle(self):
        """Clear segment data after its Action result has been finalized."""
        self.state, self.reason = 'IDLE', ''
        self.goal = None
        self.a = None
        self.result = None

    def fail(self, reason):
        """Accept an error notification, including errors from the ROS adapter."""
        self._transition_to(*self._next_state('failure', reason=reason))

    def _next_state(self, event, now=None, reason=''):
        """Decide the next state without modifying controller data.

        Events: failure, timer, valid_pose (before storage), pose (after storage), obstacle.
        """
        if self.goal is None or self.result is not None:
            return self.state, self.reason
        if event == 'failure':
            return 'ERROR', reason
        if self.groups_error is not None:
            return 'ERROR', self.groups_error

        clear_pending = (now is not None and self.obstacle_clear_started is not None
                         and now - self.obstacle_clear_started < self.c.obstacle_clear_sec)
        obstacle_blocked = self.obstacle_detected or clear_pending
        obstacle_reason = ('obstacle_detected' if self.obstacle_detected else 'obstacle_clearing')

        # Newly received validated poses can complete a run; arrival precedes pauses.
        if event == 'pose':
            if math.hypot(self.goal[0] - self.pose[0],
                          self.goal[1] - self.pose[1]) <= self.c.goal_tolerance_m:
                return 'COMPLETE', ''

        if self.state == 'IDLE':
            if event == 'pose':
                if math.hypot(self.goal[0] - self.a[0],
                              self.goal[1] - self.a[1]) < 1e-9:
                    return 'ERROR', 'degenerate_path'
                if obstacle_blocked:
                    return 'PAUSE', obstacle_reason
                return 'DRIVE', self.reason

        elif self.state == 'DRIVE':
            if event == 'timer' and math.hypot(
                    self.goal[0] - self.a[0], self.goal[1] - self.a[1]) < 1e-9:
                return 'ERROR', 'degenerate_path'
            if obstacle_blocked:
                return 'PAUSE', obstacle_reason
        elif self.state == 'PAUSE':
            if obstacle_blocked:
                return 'PAUSE', obstacle_reason
            # Resume only on a fresh clear message, never on elapsed time alone.
            if (event == 'obstacle' and self.obstacle_clear_started is not None
                    and now - self.obstacle_clear_started >= self.c.obstacle_clear_sec):
                distance = math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1])
                if distance <= self.c.goal_tolerance_m:
                    return 'COMPLETE', ''
                return 'DRIVE', ''

        # Terminal states remain fixed until the Action result is finalized.

        return self.state, self.reason

    def _transition_to(self, next_state, reason, now=None):
        """Apply a decision and maintain the data associated with each state."""
        self.state, self.reason = next_state, reason
        if next_state == 'ERROR':
            self.a = None
            self.result = ('ERROR', reason)
        elif next_state == 'COMPLETE':
            self.result = ('COMPLETE', 'goal_reached')

    def _clock(self, now):
        if now < self.last_now:
            self.fail('clock_backwards')
            self.stamp = None
            self.groups_stamp = None
            self.nearest_obstacle = None
            self.obstacle_detected = True
            self.obstacle_clear_started = None
        self.last_now = now

    def tick(self, now):
        self._clock(now)
        self._transition_to(*self._next_state('timer', now), now=now)
        if self.state == 'DRIVE':
            return track(self.a, self.goal, self.pose, self.c, self.nearest_obstacle)
        return (0., 0., 0.)

    def receive(self, x, y, yaw, stamp, now):
        self.tick(now)
        if self.result is not None:
            return False
        if not all(math.isfinite(v) for v in (x, y, yaw, stamp)):
            self.fail('nonfinite_pose')
            return False
        if stamp > now:
            self.fail('pose_timestamp')
            return False
        if self.stamp is not None and stamp <= self.stamp:
            self.fail('duplicate_or_reversed_stamp')
            return False
        self._transition_to(*self._next_state('valid_pose', now), now=now)
        self.pose = (x, y, yaw)
        self.stamp = stamp
        self._transition_to(*self._next_state('pose', now), now=now)
        return True

    def receive_obstacle(self, detected, now):
        """Store the last detection; require a new false message to finish clearing."""
        self.tick(now)
        if detected:
            self.obstacle_clear_started = None
        elif self.obstacle_detected or self.obstacle_clear_started is None:
            self.obstacle_clear_started = now
        self.obstacle_detected = detected
        self._transition_to(*self._next_state('obstacle', now), now=now)

    def receive_obstacle_groups(self, groups, stamp, now):
        """Validate the complete scan result and replace, rather than retain, repulsion."""
        self.tick(now)
        if (not math.isfinite(stamp) or stamp > now or
                (self.groups_stamp is not None and stamp <= self.groups_stamp)):
            self.reject_obstacle_groups('obstacle_groups_timestamp')
            return
        if any(not math.isfinite(r) or r <= 0 or not math.isfinite(a) for r, a in groups):
            self.reject_obstacle_groups('invalid_obstacle_group')
            return
        self.groups_error = None
        self.nearest_obstacle = min(groups, default=None, key=lambda g: g[0])
        self.groups_stamp = stamp

    def reject_obstacle_groups(self, reason):
        """Remember invalid group data until a valid group message replaces it."""
        self.groups_error = reason
        self.fail(reason)
