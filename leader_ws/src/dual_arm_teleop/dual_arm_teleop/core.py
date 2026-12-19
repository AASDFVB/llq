"""Pure safety policy. All ages use an explicitly supplied monotonic clock.

Leader positions are already URDF joint coordinates. Only MirrorMapper applies
cross-arm signs/offsets. A rejected sample never replaces the last accepted one.
"""
from dataclasses import asdict, dataclass
import math
from typing import Callable, Optional, Tuple

N = 7
Vector = Tuple[float, ...]


def finite7(values):
    return len(values) == N and all(math.isfinite(x) for x in values)


@dataclass(frozen=True)
class LeaderSample:
    position: Vector
    valid: Tuple[bool, ...]
    feedback_age: Vector
    error: Tuple[int, ...]
    stamp: int
    status_stamp: int
    received_at: float
    mode: str = 'gravity'
    fault: bool = False
    temperature: Vector = (0.,) * N


@dataclass(frozen=True)
class FollowerSample:
    position: Vector
    received_at: float  # timestamp ONLY a real STATUS reception, never a poll
    state: int = 1
    stop_reason: int = 0
    flags: int = 0
    velocity: Vector = (0.,) * N
    temperature: Vector = (0.,) * N


@dataclass(frozen=True)
class MirrorMapper:
    signs: Vector = (1.,) * N
    offsets: Vector = (0.,) * N

    def __post_init__(self):
        if not finite7(self.signs) or not finite7(self.offsets) or any(abs(x) != 1 for x in self.signs):
            raise ValueError('mapper requires seven +/-1 signs and finite offsets')

    def map(self, q):
        return tuple(s * v + o for s, v, o in zip(self.signs, q, self.offsets))


class MirrorCore:
    IDLE, ALIGNING, FOLLOWING, HOMING, STOPPED = 'IDLE', 'ALIGNING', 'FOLLOWING', 'HOMING', 'STOPPED'

    def __init__(self, *, clock: Callable[[], float], mapper=None,
                 leader_lo=(-6.28, -4.712, -6.28, -6.28, -6.28, -6.28, -6.28),
                 leader_hi=(6.28, 0., 6.28, 6.28, 6.28, 6.28, 6.28),
                 follower_lo=(-6.3,) * N, follower_hi=(6.3,) * N,
                 hold_joints=(4, 6), leader_timeout=0.2, follower_timeout=0.2,
                 max_velocity=0.25, max_step=0.005, align_tolerance=0.03,
                 align_timeout=30., home_max_velocity=0.2,
                 home_settle_tolerance=0.05, home_settle_timeout=3.0):
        self.clock, self.mapper = clock, mapper or MirrorMapper()
        self.leader_lo, self.leader_hi = tuple(leader_lo), tuple(leader_hi)
        self.follower_lo, self.follower_hi = tuple(follower_lo), tuple(follower_hi)
        for lo, hi in ((self.leader_lo, self.leader_hi), (self.follower_lo, self.follower_hi)):
            if not finite7(lo) or not finite7(hi) or any(a >= b for a, b in zip(lo, hi)):
                raise ValueError('invalid seven-axis limits')
        self.hold_joints = tuple(hold_joints)
        if any(type(i) is not int or not 0 <= i < N for i in self.hold_joints):
            raise ValueError('invalid hold joint')
        settings = (leader_timeout, follower_timeout, max_velocity, max_step, align_tolerance, align_timeout,
                    home_settle_tolerance, home_settle_timeout)
        if any(not math.isfinite(x) or x <= 0 for x in settings):
            raise ValueError('invalid safety settings')
        if not math.isfinite(home_max_velocity) or home_max_velocity <= 0:
            raise ValueError('invalid home velocity')
        self.leader_timeout, self.follower_timeout = leader_timeout, min(2.0, follower_timeout)
        self.max_velocity, self.max_step = min(.25, max_velocity), min(.05, max_step)
        self.align_tolerance, self.align_timeout = min(.5, align_tolerance), min(3600., align_timeout)
        self.home_velocity = min(.25, home_max_velocity)
        self.home_settle_tolerance = home_settle_tolerance
        self.home_settle_timeout = home_settle_timeout
        self.state, self.reason = self.IDLE, ''
        self.first_stop = None
        self.leader: Optional[LeaderSample] = None
        self.follower: Optional[FollowerSample] = None
        self.target = None
        self.held = None
        self.last_step = self.clock()
        self.started = self.last_step
        self.home_q0 = None
        self.home_start = 0.
        self.home_duration = 0.

    def stop(self, reason, context=None):
        if self.first_stop is None:
            def json_safe(value):
                if isinstance(value, float) and not math.isfinite(value):
                    return None
                if isinstance(value, dict):
                    return {key: json_safe(item) for key, item in value.items()}
                if isinstance(value, (tuple, list)):
                    return [json_safe(item) for item in value]
                return value
            self.first_stop = json_safe(dict(reason=str(reason), received_at=self.clock(),
                                             state_before=self.state, context=context))
        self.state, self.reason = self.STOPPED, str(reason)

    def _leader_ok(self, s, now):
        if s is None or not finite7(s.position) or not finite7(s.feedback_age) or not finite7(s.temperature):
            return False
        age = now - s.received_at
        return (0 <= age <= self.leader_timeout and s.stamp == s.status_stamp
                and len(s.valid) == N and all(s.valid)
                and len(s.error) == N and all(code in (0, 1) for code in s.error)
                and not s.fault and s.mode == 'gravity'
                and all(0 <= a and a + age <= self.leader_timeout for a in s.feedback_age)
                and all(lo <= q <= hi for q, lo, hi in zip(s.position, self.leader_lo, self.leader_hi)))

    def _follower_ok(self, s, now):
        return (s is not None and finite7(s.position)
                and 0 <= now - s.received_at <= self.follower_timeout
                and s.state in (0, 1, 2) and s.stop_reason == 0 and not (s.flags & 0x03)
                and all(lo <= q <= hi for q, lo, hi in zip(s.position, self.follower_lo, self.follower_hi)))

    def accept_leader(self, sample):
        if (not self._leader_ok(sample, self.clock()) or
                (self.leader is not None and sample.stamp <= self.leader.stamp)):
            self.stop('invalid_or_old_leader')
            return False
        self.leader = sample
        return True

    def accept_follower(self, sample):
        now = self.clock()
        if (not self._follower_ok(sample, now) or
                (self.follower is not None and sample.received_at <= self.follower.received_at)):
            failed = []
            if sample is None:
                failed.append('missing_sample')
            else:
                checks = (
                    ('finite_position', finite7(sample.position)),
                    ('age', 0 <= now - sample.received_at <= self.follower_timeout),
                    ('state', sample.state in (0, 1, 2)),
                    ('stop_reason', sample.stop_reason == 0),
                    ('flags', not (sample.flags & 0x03)),
                    ('bounds', all(lo <= q <= hi for q, lo, hi in
                                   zip(sample.position, self.follower_lo, self.follower_hi))),
                    ('nonincreasing_received_at', self.follower is None or
                     sample.received_at > self.follower.received_at),
                )
                failed.extend(name for name, passed in checks if not passed)
            self.stop('invalid_or_old_follower', dict(
                failed_checks=failed, now=now,
                sample=asdict(sample) if sample is not None else None,
                age=now - sample.received_at if sample is not None else None,
                previous_received_at=self.follower.received_at if self.follower is not None else None,
                follower_timeout=self.follower_timeout))
            return False
        self.follower = sample
        return True

    def healthy(self):
        now = self.clock()
        return self._leader_ok(self.leader, now) and self._follower_ok(self.follower, now)

    def follow(self, active):
        if not active:
            if self.state != self.STOPPED:
                self.state = self.IDLE
                self.target = tuple(self.follower.position) if self.follower is not None else None
            return True
        if (self.state in (self.STOPPED, self.HOMING) or not self.healthy()
                or self.follower.state not in (1, 2)):
            return False
        if self.state in (self.ALIGNING, self.FOLLOWING):
            return True  # never re-latch held joints while already following
        self.target = tuple(self.follower.position)
        self.held = self.target
        self.started = self.last_step = self.clock()
        self.state, self.reason = self.ALIGNING, ''
        return True

    def home(self):
        """Start a joint-space minimum-jerk move to the calibrated zero.

        The follower must be healthy and enabled. Homing may pre-empt
        ALIGNING/FOLLOWING; it never returns to following on its own.
        """
        if self.state == self.HOMING:
            return True
        if self.state == self.STOPPED or not self.healthy():
            return False
        if self.follower.state not in (1, 2):
            return False
        if any(not (lo <= 0.0 <= hi) for lo, hi in zip(self.follower_lo, self.follower_hi)):
            return False
        q0 = tuple(self.follower.position)
        max_err = max(abs(q) for q in q0)
        self.state, self.reason = self.HOMING, ''
        self.home_q0 = q0
        self.home_start = self.clock()
        self.home_duration = 2.0 * max_err / self.home_velocity
        self.target = q0
        self.held = (0.,) * N
        self.started = self.home_start
        self.last_step = self.home_start
        return True

    def reset(self):
        if not self.healthy():
            return False
        self.state, self.reason = self.IDLE, ''
        self.first_stop = None
        self.target = tuple(self.follower.position)
        self.last_step = self.clock()
        return True

    def desired(self):
        if self.state == self.HOMING:
            return (0.,) * N
        q = list(self.mapper.map(self.leader.position))
        for i in self.hold_joints:
            q[i] = self.held[i]
        return tuple(q)

    def step(self):
        now = self.clock()
        dt, self.last_step = now - self.last_step, now
        if self.state == self.HOMING:
            if not self.healthy():
                self.stop('stale_or_unhealthy_feedback')
                return None
            if self.follower.state not in (1, 2):
                self.stop('follower_disabled_during_home')
                return None
            elapsed = max(0.0, now - self.home_start)
            s = 1.0 if self.home_duration <= 0 else min(1.0, elapsed / self.home_duration)
            blend = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
            self.target = tuple(q0 * (1.0 - blend) for q0 in self.home_q0)
            if (elapsed >= self.home_duration
                    and (max(abs(q) for q in self.follower.position) <= self.home_settle_tolerance
                         or elapsed >= self.home_duration + self.home_settle_timeout)):
                self.state, self.reason = self.IDLE, ''
                self.target = (0.,) * N
            return self.target
        if self.state not in (self.ALIGNING, self.FOLLOWING):
            return None
        if not math.isfinite(dt) or dt < 0 or not self.healthy():
            self.stop('stale_or_unhealthy_feedback')
            return None
        desired = self.desired()
        if not finite7(desired) or any(not lo <= q <= hi for q, lo, hi in zip(desired, self.follower_lo, self.follower_hi)):
            self.stop('mapped_target_out_of_range')
            return None
        if self.state == self.ALIGNING and now - self.started >= self.align_timeout:
            self.stop('alignment_timeout')
            return None
        delta = min(self.max_step, self.max_velocity * dt)
        self.target = tuple(t + max(-delta, min(delta, d - t)) for t, d in zip(self.target, desired))
        internal_error = max(abs(d - t) for d, t in zip(desired, self.target))
        actual_error = max(abs(d - a) for d, a in zip(desired, self.follower.position))
        if self.state == self.ALIGNING and internal_error <= 1e-9 and actual_error <= self.align_tolerance:
            self.state = self.FOLLOWING
        return self.target

    def snapshot(self):
        error = None
        if self.leader is not None and self.follower is not None and self.held is not None:
            error = [d - a for d, a in zip(self.desired(), self.follower.position)]
        return dict(state=self.state, reason=self.reason, first_stop=self.first_stop, tracking_error=error,
                    max_tracking_error=max(map(abs, error)) if error is not None else None,
                    healthy=self.healthy(), target=self.target)
