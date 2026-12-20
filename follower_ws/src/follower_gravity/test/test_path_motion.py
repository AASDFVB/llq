import json
import math

import pytest

from follower_gravity.path_motion import PathMotion


def point(q=0.):
    return [q, 0., 0., 0., 0., 0.]


def motion():
    return PathMotion([dict(lower=-1., upper=1.) for _ in range(6)])


def start(m, positions=None, times=None, **kwargs):
    args = dict(positions=positions or [point(), point(.04)],
                times=times or [0., 2.], current6=point(), velocities6=point(),
                now=0., plan_id='plan-1')
    args.update(kwargs)
    m.start(**args)


def tick(m, until, q=None, dq=None, step=.05):
    """Supply frequent feedback, optionally fixed rather than perfect tracking."""
    result = None
    count = round(until / step)
    for k in range(count + 1):
        t = round(k * step, 10)
        # For a two-point 2s fixture, perfect model feedback.
        s = min(1., t / 2.)
        current = point(.04 * s ** 3 * (10 + s * (-15 + 6*s))) if q is None else q
        result = m.step(current, dq or point(), t)
        if not m.active:
            break
    return result


def test_executes_intermediate_waypoint_not_endpoint_interpolation():
    m = motion()
    start(m, [point(), point(.04), point()], [0., 2., 4.])
    commands = {}
    for k in range(81):
        t = k * .05
        commands[round(t, 2)] = m.step(point(), point(), t)
    assert commands[1.][0] == pytest.approx(.02)
    assert commands[2.][0] == pytest.approx(.04)
    assert commands[3.][0] == pytest.approx(.02)
    assert commands[4.][0] == pytest.approx(0.)
    # Zero first derivative on either side of the intermediate stop.
    assert commands[2.][0] - commands[1.95][0] < .00001
    assert commands[2.][0] - commands[2.05][0] < .00001


def test_measured_arrival_requires_continuous_position_and_speed_window():
    m = motion()
    start(m)
    tick(m, 2.15)
    assert m.state == 'settling'
    m.step(point(.04), point(.041), 2.2)
    for t in (2.25, 2.3, 2.35, 2.4, 2.45, 2.5):
        assert m.step(point(.04), point(), t) == point(.04)
    assert m.step(point(.04), point(), 2.55) is None
    assert m.state == 'succeeded' and not m.active
    assert m.goal == point(.04)
    m.cancel('late_cancel')
    assert m.state == 'succeeded'


@pytest.mark.parametrize('changes, match', [
    ({'times': [0., .5]}, 'peak velocity'),
    ({'positions': [point(), point(.008)], 'times': [0., .25]}, 'peak acceleration'),
    ({'current6': point(.021)}, 'first waypoint'),
    ({'velocities6': point(.051)}, 'start velocity'),
    ({'positions': [point(), point(.101)]}, 'displacement'),
    ({'positions': [point(), point(math.nan)]}, 'finite'),
    ({'current6': point(math.inf)}, 'finite'),
    ({'velocities6': point(math.nan)}, 'finite'),
    ({'times': [0., math.inf]}, 'finite'),
    ({'now': math.nan}, 'finite'),
    ({'times': [.1, 2.]}, 'time zero'),
    ({'times': [0., 61.]}, 'at most 60'),
    ({'times': [0., -.5]}, 'time zero'),
    ({'times': [0., .2]}, 'at least .25'),
    ({'positions': [point()]}, '2..100'),
    ({'times': [0., 1., 2.]}, 'matching'),
    ({'positions': [point(), [0.] * 5]}, 'six finite'),
    ({'plan_id': ''}, 'plan_id'),
    ({'plan_id': 'x' * 129}, 'plan_id'),
])
def test_invalid_start_is_atomic(changes, match):
    m = motion()
    before = vars(m).copy()
    with pytest.raises(ValueError, match=match):
        start(m, **changes)
    assert vars(m) == before
    start(m)  # Failed request did not consume the id.


def test_bounds_excursion_and_waypoint_count_limits():
    m = motion()
    m._bounds = ((-.03, .03),) * 6
    with pytest.raises(ValueError, match='bounds'):
        start(m)
    m = motion()
    points = [point(k * .06) for k in range(10)]
    with pytest.raises(ValueError, match='excursion'):
        start(m, points, [2. * k for k in range(10)])
    with pytest.raises(ValueError, match='2..100'):
        start(m, [point()] * 101, [k * .25 for k in range(101)])
    with pytest.raises(ValueError, match='at least .25'):
        start(m, [point()] * 3, [0., 1., 1.])


def test_busy_duplicate_cancel_and_bounded_replay_cache():
    m = motion()
    start(m)
    before = vars(m).copy()
    with pytest.raises(ValueError, match='in progress'):
        start(m, plan_id='other')
    assert vars(m) == before
    m.cancel('operator_cancel')
    assert m.step(point(), point(), 0.) is None
    assert m.state == 'cancelled' and m.reason == 'operator_cancel'
    m.cancel('different')
    assert m.reason == 'operator_cancel'
    with pytest.raises(ValueError, match='Duplicate'):
        start(m)
    for k in range(64):
        start(m, plan_id=f'next-{k}')
        m.cancel()
    start(m)  # Exactly 64 recent accepted ids retained.


@pytest.mark.parametrize('q,dq,now,reason', [
    (point(.101), point(), .05, 'tracking_error'),
    (point(math.nan), point(), .05, 'invalid_feedback'),
    (point(), point(math.inf), .05, 'invalid_feedback'),
    (point(), point(), math.nan, 'invalid_feedback'),
    (point(), point(), -.01, 'invalid_time'),
    (point(), point(), .101, 'feedback_timeout'),
])
def test_feedback_faults_cancel_and_raise(q, dq, now, reason):
    m = motion()
    start(m)
    with pytest.raises(ValueError):
        m.step(q, dq, now)
    assert not m.active and m.state == 'cancelled' and m.reason == reason
    assert m.last_diagnostic
    json.dumps(m.last_diagnostic, allow_nan=False)
    assert {'q', 'dq', 'target', 'error', 'elapsed', 'segment'} <= m.last_diagnostic.keys()


def test_feedback_clock_strict_after_first_sample_and_point_one_allowed():
    m = motion()
    start(m)
    m.step(point(), point(), 0.)
    m.step(point(), point(), .1)
    with pytest.raises(ValueError, match='strictly increase'):
        m.step(point(), point(), .1)
    assert m.state == 'cancelled'


def test_settle_timeout_returns_none_not_goal_success():
    m = motion()
    start(m)
    assert tick(m, 5., q=point()) is None
    assert m.state == 'not_reached' and m.reason == 'settle_timeout'
    assert m.goal == point(.04)
    assert m.plan_id == 'plan-1' and m.duration == 2.


def test_rejected_new_plan_preserves_previous_terminal_result():
    m = motion()
    start(m)
    tick(m, 2.3)
    before = vars(m).copy()
    with pytest.raises(ValueError):
        start(m, current6=point(math.nan), plan_id='new-plan')
    assert vars(m) == before
