from types import SimpleNamespace as NS
import pytest
from follower_gravity.controller import Controller
from follower_gravity.jog import Jog
from follower_gravity.gripper import finger_positions
from test_persistent_hold import runtime
from test_controller_path import path_runtime


def test_new_jog_starts_from_previous_hold_target_not_measured(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    q[2]=0.
    old_hold=.018
    o.target[2]=old_hold
    o.samples[2]['raw_position']=(q[2]-o.axes[2]['offset'])*o.axes[2]['direction']*o.axes[2]['ratio']
    resp=NS()
    Controller.start_jog(o,NS(joint_name='J2',target=.01),resp)
    assert resp.accepted
    assert o.jog.initial==pytest.approx(old_hold)
    assert o.jog.measured_start==pytest.approx(q[2])
    tick()
    # The first command is continuous with the old hold target -> no torque step.
    assert o.target[2]==pytest.approx(old_hold,abs=1e-5)
    assert o.target[2]!=pytest.approx(q[2],abs=1e-5)
    # Request admission still used the actual measured position.
    assert o.jog.goal==pytest.approx(.01)


def test_gripper_jog_takes_over_held_opening_continuously(monkeypatch):
    o,q,clock,sent,tick,opening=path_runtime(monkeypatch)
    o.gripper_target=.995  # held PM target differs from measured PM (1.0)
    resp=NS()
    target_open=opening-.0005
    Controller.start_jog(o,NS(joint_name='J6L',target=target_open),resp)
    assert resp.accepted
    expected_hold_open=finger_positions(o.gripper_target+o.gripper_shift,o.gripper)[0]
    assert o.jog.initial==pytest.approx(expected_hold_open)
    assert o.jog.measured_start==pytest.approx(opening)
    tick()
    # First gripper command continues from held PM target, not measured raw PM.
    assert o.last_gripper_command['target_pm']==pytest.approx(.995,abs=1e-5)


def test_large_hold_error_rejected_instead_of_jumping(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    q[2]=0.
    o.target[2]=.05  # exceeds 2 * jog tolerance (.04 rad)
    o.samples[2]['raw_position']=(q[2]-o.axes[2]['offset'])*o.axes[2]['direction']*o.axes[2]['ratio']
    resp=NS()
    Controller.start_jog(o,NS(joint_name='J2',target=.01),resp)
    assert not resp.accepted and 'takeover' in resp.reason
    assert not o.jog.active
