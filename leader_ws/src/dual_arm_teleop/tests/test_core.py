from dataclasses import replace
import math
from types import SimpleNamespace as NS
import pytest
from dual_arm_teleop.core import LeaderSample, FollowerSample, MirrorCore, MirrorMapper
from dual_arm_teleop.node import SampleMatcher


class Clock:
    def __init__(self): self.now = 100.
    def __call__(self): return self.now
    def advance(self, dt=.02): self.now += dt


def leader(clock, q=(0.,) * 7, stamp=1, **kw):
    return LeaderSample(q, (True,) * 7, (0.,) * 7, (0,) * 7,
                        stamp, stamp, clock(), **kw)


def ready(**options):
    clock = Clock()
    core = MirrorCore(clock=clock, **options)
    assert core.accept_leader(leader(clock))
    assert core.accept_follower(FollowerSample((0.,) * 7, clock()))
    return core, clock


@pytest.mark.parametrize('change', [
    {'position': (math.nan,) + (0.,) * 6}, {'valid': (False,) + (True,) * 6},
    {'feedback_age': (.201,) + (0.,) * 6}, {'feedback_age': (-1.,) * 7},
    {'error': (0, 0, 2, 0, 0, 0, 0)}, {'fault': True}, {'mode': 'disabled'},
    {'status_stamp': 4}, {'position': (0., .01, 0., 0., 0., 0., 0.)},
])
def test_invalid_leader_never_refreshes(change):
    core, clock = ready()
    previous = core.leader
    clock.advance()
    assert not core.accept_leader(replace(leader(clock, stamp=2), **change))
    assert core.leader is previous
    assert core.state == core.STOPPED


def test_leader_sample_defaults_to_gravity():
    core, clock = ready()
    assert leader(clock).mode == 'gravity'
    assert core.leader.mode == 'gravity'
    assert core.healthy()


@pytest.mark.parametrize('mode', ['passive', 'hold', 'disabled', '', 'Gravity', 'gravity ', None])
def test_non_gravity_mode_stops_following_without_refresh(mode):
    core, clock = ready()
    assert core.follow(True)
    clock.advance()
    assert core.step() is not None
    assert core.state == core.FOLLOWING
    previous = core.leader
    assert not core.accept_leader(leader(clock, stamp=2, mode=mode))
    assert core.leader is previous
    assert core.state == core.STOPPED
    assert core.reason == 'invalid_or_old_leader'
    assert core.step() is None
    assert not core.follow(True)


def test_old_stamp_rejected_without_refresh():
    core, clock = ready()
    previous = core.leader
    clock.advance()
    assert not core.accept_leader(leader(clock))
    assert core.leader is previous


def test_follow_needs_both_fresh_samples():
    core, clock = ready()
    clock.advance(.201)
    assert not core.follow(True)
    assert not core.reset()
    core.accept_leader(leader(clock, stamp=2))
    assert not core.follow(True)


def test_actual_feedback_required_for_alignment_not_just_target():
    core, clock = ready()
    core.accept_leader(leader(clock, q=(.04, 0., 0., 0., 0., 0., 0.), stamp=2))
    assert core.follow(True)
    for i in range(10):
        clock.advance()
        core.accept_leader(leader(clock, q=(.04, 0., 0., 0., 0., 0., 0.), stamp=i + 3))
        core.accept_follower(FollowerSample((0.,) * 7, clock()))
        core.step()
    assert core.target[0] == pytest.approx(.04)
    assert core.state == core.ALIGNING
    clock.advance()
    core.accept_follower(FollowerSample((.04, 0., 0., 0., 0., 0., 0.), clock()))
    core.step()
    assert core.state == core.FOLLOWING
    assert core.snapshot()['max_tracking_error'] == 0


def test_internal_target_must_arrive_even_when_actual_already_there():
    core, clock = ready()
    core.accept_leader(leader(clock, q=(.02, 0., 0., 0., 0., 0., 0.), stamp=2))
    core.follow(True)
    clock.advance()
    core.accept_follower(FollowerSample((.02, 0., 0., 0., 0., 0., 0.), clock()))
    core.step()
    assert core.state == core.ALIGNING


def test_held_joints_latched_actual_not_relatched():
    core, clock = ready()
    core.follow(True)
    clock.advance()
    q = (0., 0., 0., 0., .1, 0., .1)
    core.accept_leader(leader(clock, q=q, stamp=2))
    core.accept_follower(FollowerSample(q, clock()))
    assert core.follow(True)
    target = core.step()
    assert target[4] == target[6] == 0.


@pytest.mark.parametrize('dt,step', [(.01, .0025), (.02, .005), (.1, .005)])
def test_actual_dt_velocity_and_hard_step(dt, step):
    core, clock = ready()
    core.accept_leader(leader(clock, q=(1., 0., 0., 0., 0., 0., 0.), stamp=2))
    core.follow(True)
    clock.advance(dt)
    assert core.step()[0] == pytest.approx(step)


def test_30_second_timeout_stops():
    core, clock = ready()
    core.accept_leader(leader(clock, q=(1., 0., 0., 0., 0., 0., 0.), stamp=2))
    core.follow(True)
    clock.advance(30.)
    core.accept_leader(leader(clock, q=(1., 0., 0., 0., 0., 0., 0.), stamp=3))
    core.accept_follower(FollowerSample((0.,) * 7, clock()))
    assert core.step() is None
    assert core.reason == 'alignment_timeout'


def test_mapped_limit_latches_not_clamp():
    core, clock = ready(mapper=MirrorMapper(offsets=(7., 0., 0., 0., 0., 0., 0.)))
    core.follow(True)
    clock.advance()
    assert core.step() is None
    assert core.state == core.STOPPED


def test_stale_stream_stops_and_reset_does_not_follow():
    core, clock = ready()
    core.follow(True)
    clock.advance(.21)
    assert core.step() is None
    assert core.state == core.STOPPED
    core.accept_leader(leader(clock, stamp=2))
    core.accept_follower(FollowerSample((0.,) * 7, clock()))
    assert core.reset()
    assert core.state == core.IDLE
    assert core.step() is None


@pytest.mark.parametrize('state,reason,flags', [(4, 0, 0), (3, 1, 0), (1, 0, 1), (1, 0, 2)])
def test_bad_follower_status(state, reason, flags):
    core, clock = ready()
    old = core.follower
    clock.advance()
    assert not core.accept_follower(FollowerSample((0.,) * 7, clock(), state, reason, flags))
    assert core.follower is old
    assert core.state == core.STOPPED


def test_first_stop_preserves_initial_reason_and_follower_rejection():
    core, clock = ready()
    previous = core.follower
    bad = replace(previous, flags=3, state=3, stop_reason=1)
    assert not core.accept_follower(bad)
    first = core.snapshot()['first_stop']
    assert first['reason'] == 'invalid_or_old_follower'
    assert first['context']['failed_checks'] == ['state', 'stop_reason', 'flags', 'nonincreasing_received_at']
    assert first['context']['sample']['state'] == 3
    assert first['context']['previous_received_at'] == previous.received_at
    assert first['context']['age'] == 0.
    assert first['context']['now'] == clock()
    core.stop('later_reason')
    assert core.reason == 'later_reason'
    assert core.snapshot()['first_stop'] == first
    clock.advance(.201)
    assert not core.reset()
    assert core.snapshot()['first_stop'] == first
    core.accept_leader(leader(clock, stamp=2))
    assert core.accept_follower(replace(previous, received_at=clock()))
    assert core.reset()
    assert core.snapshot()['first_stop'] is None
    core.stop('next_episode')
    assert core.snapshot()['first_stop']['reason'] == 'next_episode'


def test_generic_first_stop_is_not_replaced_by_estop_feedback():
    core, clock = ready()
    core.stop('leader_status_unhealthy')
    first = core.snapshot()['first_stop']
    clock.advance()
    assert not core.accept_follower(replace(core.follower, received_at=clock(), state=3, stop_reason=1))
    assert core.reason == 'invalid_or_old_follower'
    assert core.snapshot()['first_stop'] == first
    assert first['reason'] == 'leader_status_unhealthy'
    assert first['state_before'] == core.IDLE


@pytest.mark.parametrize('change,check', [
    ({'position': (math.nan,) + (0.,) * 6}, 'finite_position'),
    ({'received_at': 99.}, 'age'),
    ({'received_at': 101.}, 'age'),
    ({'position': (7.,) + (0.,) * 6}, 'bounds'),
])
def test_first_stop_diagnostics_are_json_safe(change, check):
    import json
    core, clock = ready()
    assert not core.accept_follower(replace(core.follower, **change))
    first = core.snapshot()['first_stop']
    assert check in first['context']['failed_checks']
    json.dumps(core.snapshot(), allow_nan=False)


def test_mapping_uses_urdf_coordinates_once():
    assert MirrorMapper(signs=(-1.,) * 7, offsets=(.1,) * 7).map((.2,) * 7) == pytest.approx((-.1,) * 7)


def test_exact_stamp_matching_name_reordering_and_receipt_age():
    clock = Clock()
    names = ['j' + str(i) for i in range(7)]
    matcher = SampleMatcher(names, clock)
    header = lambda n: NS(stamp=NS(sec=0, nanosec=n))
    pos = NS(header=header(7), name=list(reversed(names)), position=list(range(7)))
    status = NS(header=header(8), joint_names=names, valid=[True] * 7,
                feedback_age=[0.] * 7, error_code=[0] * 7, temperature=[20.] * 7,
                mode='gravity', fault=False)
    assert matcher.push('position', pos) is None
    clock.advance(.1)
    assert matcher.push('status', status) is None
    status.header = header(7)
    sample = matcher.push('status', status)
    assert sample.position == tuple(reversed(range(7)))
    assert sample.received_at == 100.


def test_home_is_minimum_jerk_and_finishes_after_settle_timeout():
    clock = Clock()
    core = MirrorCore(clock=clock, home_max_velocity=.2, home_settle_tolerance=.01,
                      home_settle_timeout=.2)
    q0 = (.4, -1., .2, 0., 0., 0., .1)
    assert core.accept_leader(leader(clock))
    assert core.accept_follower(FollowerSample(q0, clock(), state=2))
    assert core.home()
    assert core.state == core.HOMING
    assert core.home_duration == pytest.approx(10.)
    assert core.step() == q0
    clock.now = 105.
    assert core.accept_leader(leader(clock, stamp=2))
    assert core.accept_follower(FollowerSample(q0, clock(), state=2))
    assert core.step() == pytest.approx(tuple(.5 * q for q in q0))
    clock.now = 110.
    assert core.accept_leader(leader(clock, stamp=3))
    assert core.accept_follower(FollowerSample(q0, clock(), state=2))
    assert core.step() == (0.,) * 7
    assert core.state == core.HOMING
    clock.now = 110.2
    assert core.accept_leader(leader(clock, stamp=4))
    assert core.accept_follower(FollowerSample(q0, clock(), state=2))
    assert core.step() == (0.,) * 7
    assert core.state == core.IDLE and core.reason == ''


def test_home_completes_when_actual_reaches_tolerance():
    clock = Clock()
    core = MirrorCore(clock=clock, home_settle_tolerance=.05)
    q0 = (.2, 0., 0., 0., 0., 0., 0.)
    assert core.accept_leader(leader(clock))
    assert core.accept_follower(FollowerSample(q0, clock(), state=2))
    assert core.home()
    clock.now += 1.
    assert core.accept_leader(leader(clock, stamp=2))
    assert core.accept_follower(FollowerSample((0.,) * 7, clock(), state=2))
    assert core.step() != (0.,) * 7  # still on the trajectory before its end
    clock.now = core.home_start + core.home_duration
    assert core.accept_leader(leader(clock, stamp=3))
    assert core.accept_follower(FollowerSample((0.,) * 7, clock(), state=2))
    assert core.step() == (0.,) * 7
    assert core.state == core.IDLE


def test_home_requires_healthy_enabled_follower_and_blocks_follow():
    core, clock = ready()
    core.follower = replace(core.follower, state=0)
    assert not core.home()
    assert core.state == core.IDLE
    core, clock = ready()
    core.follower = replace(core.follower, state=2, position=(.2, 0., 0., 0., 0., 0., 0.))
    assert core.follow(True)
    assert core.home()
    assert core.state == core.HOMING
    assert not core.follow(True)
    core, clock = ready()
    clock.advance(.3)
    assert not core.home()


def test_home_stops_if_follower_disabled_mid_move():
    core, clock = ready()
    core.follower = replace(core.follower, state=2, position=(.2, 0., 0., 0., 0., 0., 0.))
    assert core.home()
    clock.advance(.02)
    assert core.accept_leader(leader(clock, stamp=2))
    assert core.accept_follower(FollowerSample((.2, 0., 0., 0., 0., 0., 0.), clock(), state=0))
    assert core.step() is None
    assert core.state == core.STOPPED
    assert core.reason == 'follower_disabled_during_home'
