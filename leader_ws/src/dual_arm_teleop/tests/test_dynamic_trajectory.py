"""Synthetic dynamics verification, not a hardware precision claim."""
from dataclasses import replace
import math
from types import SimpleNamespace as NS
import pytest
from dual_arm_teleop.core import MirrorCore, MirrorMapper
from dual_arm_teleop.link import MockFollowerLink
from dual_arm_teleop.node import SampleMatcher
from dual_arm_teleop.protocol import CMD_ENABLE
from test_core import Clock


def test_asymmetric_trajectory_names_mapping_holds_actual_alignment_and_stale_stop():
    clock = Clock()
    names = ['axis_' + str(i) for i in range(7)]
    matcher = SampleMatcher(names, clock)
    signs = (-1., 1., -1., 1., -1., 1., -1.)
    offsets = (.03, -.04, .05, -.06, .07, -.08, .09)
    core = MirrorCore(clock=clock, mapper=MirrorMapper(signs, offsets))
    link = MockFollowerLink(clock=clock)
    initial_actual = (.02, -.03, .04, -.05, .12, -.07, -.14)
    link.sample = replace(link.sample, position=initial_actual)
    link.target = initial_actual
    stamp = 0

    def source(q):
        nonlocal stamp
        stamp += 1
        header = NS(stamp=NS(sec=0, nanosec=stamp))
        # Independent permutations prove matching is by name, not array index.
        p_order, s_order = (6, 2, 0, 5, 3, 1, 4), (1, 4, 6, 0, 5, 2, 3)
        position = NS(header=header, name=[names[i] for i in p_order], position=[q[i] for i in p_order])
        status = NS(header=header, joint_names=[names[i] for i in s_order],
                    valid=[True] * 7, feedback_age=[0.] * 7, error_code=[1] * 7,
                    temperature=[25.] * 7, mode='gravity', fault=False)
        assert matcher.push('status', status) is None
        sample = matcher.push('position', position)
        assert sample.position == tuple(q)
        assert core.accept_leader(sample)
        return sample

    # Seven distinct, nonzero source coordinates; axis1 stays in URDF limits.
    q0 = (.31, -.42, .23, -.34, .45, -.26, .57)
    source(q0)
    clock.advance()
    core.accept_follower(link.poll()[0])
    link.command(CMD_ENABLE)
    clock.advance()
    core.accept_follower(link.poll()[0])
    assert core.follow(True)
    desired = tuple(initial_actual[i] if i in (4, 6) else signs[i] * q0[i] + offsets[i] for i in range(7))
    assert core.desired() == pytest.approx(desired)

    # Hold feedback motion back while retaining fresh actual STATUS packets.
    # Internal target arrives, but actual error prevents FOLLOWING.
    for _ in range(120):
        clock.advance()
        source(q0)
        frozen_feedback = replace(link.sample, position=initial_actual, received_at=clock())
        assert core.accept_follower(frozen_feedback)
        target = core.step()
        assert target is not None
        link.set_target(target)
    assert core.target == pytest.approx(desired)
    assert core.state == core.ALIGNING
    assert core.snapshot()['max_tracking_error'] > .03

    # Resume simulated movement; transition requires measured feedback to arrive.
    for _ in range(140):
        clock.advance()
        source(q0)
        assert core.accept_follower(link.poll()[0])
        target = core.step()
        link.set_target(target)
        if core.state == core.FOLLOWING:
            assert core.snapshot()['max_tracking_error'] <= .03
            assert core.target == pytest.approx(core.desired())
            break
    assert core.state == core.FOLLOWING

    # 8 seconds of slow, non-symmetric dynamic motion at 50Hz.
    peak_dynamic_error = 0.
    for k in range(400):
        clock.advance()
        q = tuple(base + (.011 + .003 * i) * math.sin(.025 * k + .37 * i) for i, base in enumerate(q0))
        latest = source(q)
        assert core.accept_follower(link.poll()[0])
        previous = core.target
        target = core.step()
        assert target is not None and core.state == core.FOLLOWING
        assert max(abs(a - b) for a, b in zip(previous, target)) <= .005 + 1e-12
        assert target[4] == initial_actual[4]
        assert target[6] == initial_actual[6]
        link.set_target(target)
        error = core.snapshot()['max_tracking_error']
        peak_dynamic_error = max(peak_dynamic_error, error)
    assert peak_dynamic_error < .03

    # Replaying a source stamp cannot refresh it, even with a new receipt time.
    accepted = core.leader
    clock.advance()
    assert not core.accept_leader(replace(latest, received_at=clock()))
    assert core.leader is accepted
    assert core.state == core.STOPPED
    assert core.step() is None
    assert not core.follow(True)
    link.close()
