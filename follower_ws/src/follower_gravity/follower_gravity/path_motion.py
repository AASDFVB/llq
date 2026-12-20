"""Bounded six-axis, stop-at-every-waypoint path execution; no device or ROS I/O.

Times are seconds on a caller-provided monotonic clock. Admission is atomic:
invalid requests neither consume a plan id nor change the previous result.
"""

from bisect import bisect_right
from collections import deque
import math
from numbers import Real
from .motion_contract import path_sample


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(label + ' must be a finite number')
    try:
        result = float(value)
    except (ValueError, OverflowError):
        raise ValueError(label + ' must be a finite number') from None
    if not math.isfinite(result):
        raise ValueError(label + ' must be a finite number')
    return result


def _vector(values, label):
    try:
        result = tuple(_number(x, label) for x in values)
    except TypeError:
        raise ValueError(label + ' must contain six finite numbers') from None
    if len(result) != 6:
        raise ValueError(label + ' must contain six finite numbers')
    return result


class PathMotion:
    """Validate and evaluate piecewise quintics with zero waypoint velocity.

    ``axes`` is the six arm-axis mappings (a seventh gripper mapping is allowed
    and ignored). Each needs finite ``lower`` and ``upper`` joint bounds.
    ``step`` returns a six-position command while active; on success the caller
    holds ``goal``, on ``not_reached`` it holds actual feedback. Invalid feedback
    and tracking faults cancel and raise ValueError so the caller can stop.
    """

    def __init__(self, axes):
        try:
            axes = tuple(axes)
            if len(axes) not in (6, 7):
                raise ValueError('Path requires six arm axes')
            bounds = tuple((_number(a['lower'], 'lower bound'),
                            _number(a['upper'], 'upper bound')) for a in axes[:6])
        except (TypeError, KeyError):
            raise ValueError('Path requires six bounded arm axes') from None
        if any(lo >= hi for lo, hi in bounds):
            raise ValueError('Invalid path joint bounds')
        self._bounds = bounds
        self._recent_ids = deque(maxlen=64)
        self.state, self.reason = 'idle', ''
        self.plan_id = None
        self.goal = None
        self.duration = 0.0
        self.last_diagnostic = {}

    @property
    def active(self):
        return self.state in ('moving', 'settling')

    def start(self, positions, times, current6, velocities6, now, plan_id):
        """Fully revalidate a client plan before changing any execution state."""
        if self.active:
            raise ValueError('Path already in progress')
        if not isinstance(plan_id, str) or not plan_id.strip() or len(plan_id) > 128:
            raise ValueError('Path plan_id must be a nonempty string of at most 128 characters')
        if plan_id in self._recent_ids:
            raise ValueError('Duplicate path plan_id')
        now = _number(now, 'start time')
        current = _vector(current6, 'current positions')
        velocities = _vector(velocities6, 'current velocities')
        try:
            points = tuple(_vector(p, 'waypoint') for p in positions)
            stamps = tuple(_number(t, 'path time') for t in times)
        except TypeError:
            raise ValueError('Path positions and times must be sequences') from None
        if not 2 <= len(points) <= 100 or len(stamps) != len(points):
            raise ValueError('Path requires 2..100 waypoints and matching times')
        if stamps[0] != 0 or not 0 < stamps[-1] <= 60:
            raise ValueError('Path must start at time zero and last at most 60s')
        if any(abs(v) > .05 for v in velocities):
            raise ValueError('Path start velocity exceeds .05rad/s')
        if any(abs(p - q) > .02 for p, q in zip(points[0], current)):
            raise ValueError('Path first waypoint differs from feedback by >.02rad')
        for point in (current,) + points:
            if any(not lo <= q <= hi for q, (lo, hi) in zip(point, self._bounds)):
                raise ValueError('Path position outside joint bounds')
        for point in points:
            if any(abs(q - q0) > .5 for q, q0 in zip(point, points[0])):
                raise ValueError('Path excursion exceeds .5rad from first waypoint')
        for index in range(1, len(points)):
            dt = stamps[index] - stamps[index - 1]
            if dt < .25:
                raise ValueError('Path times must increase by at least .25s')
            for q, previous in zip(points[index], points[index - 1]):
                delta = abs(q - previous)
                if delta > .1:
                    raise ValueError('Path segment displacement exceeds .1rad')
                if 1.875 * delta / dt > .08:
                    raise ValueError('Path segment peak velocity exceeds .08rad/s')
                # Conservative rounded-up analytic maximum: 10/sqrt(3).
                if 5.774 * delta / (dt * dt) > .2:
                    raise ValueError('Path segment peak acceleration exceeds .2rad/s^2')

        self._points, self._times = points, stamps
        self._started, self._last = now, now
        self._has_feedback = False
        self._settled_since = None
        self.plan_id, self.goal, self.duration = plan_id, list(points[-1]), stamps[-1]
        self.state, self.reason = 'moving', ''
        self.last_diagnostic = dict(q=list(current), dq=list(velocities),
                                    target=list(points[0]),
                                    error=[q - p for q, p in zip(current, points[0])],
                                    elapsed=0., segment=0)
        self._recent_ids.append(plan_id)

    def cancel(self, reason='operator_cancel'):
        """Cancel an active path; preserve terminal state on subsequent calls."""
        if self.active:
            self.state, self.reason = 'cancelled', reason
            self.last_diagnostic = dict(self.last_diagnostic, reason=str(reason))

    def _fault(self, reason, message):
        self.cancel(reason)
        self.last_diagnostic = dict(self.last_diagnostic, message=message)
        raise ValueError(message)

    def step(self, q6, dq6, now):
        if not self.active:
            return None
        try:
            current = _vector(q6, 'feedback positions')
            velocity = _vector(dq6, 'feedback velocities')
            now = _number(now, 'feedback time')
        except ValueError as exc:
            self._fault('invalid_feedback', str(exc))
        interval = now - self._last
        elapsed = now - self._started
        index = min(len(self._points) - 2,
                    max(0, bisect_right(self._times, elapsed) - 1))
        self.last_diagnostic = dict(q=list(current), dq=list(velocity),
                                    target=None, error=None, elapsed=elapsed,
                                    segment=index)
        if interval < 0 or (self._has_feedback and interval <= 0):
            self._fault('invalid_time', 'Path feedback time must strictly increase')
        if interval > .1 + 1e-12:
            self._fault('feedback_timeout', 'Path feedback gap exceeds .1s')

        target = path_sample(self._points,self._times,elapsed)
        self.last_diagnostic.update(target=list(target),
                                    error=[q - target_q for q, target_q in zip(current, target)])
        if any(abs(q - target_q) > .10 for q, target_q in zip(current, target)):
            self._fault('tracking_error', 'Path tracking error exceeds .10rad')

        self._last, self._has_feedback = now, True
        if elapsed >= self.duration:
            self.state = 'settling'
            arrived = (all(abs(q - goal) <= .02 for q, goal in zip(current, target))
                       and all(abs(v) <= .04 for v in velocity))
            if arrived:
                if self._settled_since is None:
                    self._settled_since = now
                if now - self._settled_since >= .3 - 1e-12:
                    self.state, self.reason = 'succeeded', 'measured_arrival'
                    self.last_diagnostic['message'] = 'Goal held within tolerance for .3s'
                    return None
            else:
                self._settled_since = None
            if elapsed >= self.duration + 3:
                self.state, self.reason = 'not_reached', 'settle_timeout'
                self.last_diagnostic['message'] = 'Goal not reached within 3s after path end'
                return None
        return list(target)
