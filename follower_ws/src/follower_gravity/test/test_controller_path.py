from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
from follower_gravity.controller import Controller
from follower_gravity.path_motion import PathMotion
from test_persistent_hold import runtime


def path_runtime(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.path=PathMotion(o.axes)
    o.gripper_on=True;o.gripper=o.cfg['gripper_hold'];o.gripper_shift=.01
    o.gripper_target=1.
    o.last_gripper_command=None;o.first_fault=None
    o.get_logger=lambda:Mock()
    old_poll=o.bus.poll.side_effect
    def poll():
        vals=old_poll()
        vals[6]=dict(raw_position=1.,velocity=0.,torque=0.,error=1,temperature=24.,stamp=clock[0])
        return vals
    o.bus.poll.side_effect=poll;o.samples=poll()
    from follower_gravity.gripper import finger_positions
    opening=finger_positions(1.01,o.gripper)[0]
    return o,q,clock,sent,tick,opening


def test_request_full_path_executes_middle_and_holds_end(monkeypatch):
    o,q,clock,sent,tick,opening=path_runtime(monkeypatch)
    first=q.copy();middle=q.copy();end=q.copy()
    middle[1]+=.02;end[1]-=.01
    req=NS(positions=first+middle+end,times=[0.,1.,2.2],gripper_position=opening,plan_id='integration')
    resp=NS();Controller.start_path(o,req,resp)
    assert resp.accepted
    o.bus.gripper_send.assert_not_called()  # admission only; no immediate sends
    reached_middle=False
    for _ in range(300):
        tick()
        q[:]=o.target
        reached_middle|=o.target[1]>first[1]+.019
        if not o.path.active:break
    assert reached_middle and o.path.state=='succeeded'
    assert o.target==pytest.approx(end)
    tick();assert o.target==pytest.approx(end)


def test_path_rejects_cli_drift_and_interleaving_without_io(monkeypatch):
    o,q,clock,sent,tick,opening=path_runtime(monkeypatch)
    req=NS(positions=q+q,times=[0.,1.],gripper_position=opening,plan_id='gates')
    resp=NS();o.cfg['operation_mode']='cli'
    Controller.start_path(o,req,resp);assert not resp.accepted
    o.cfg['operation_mode']='viser';req.gripper_position=opening+.002
    Controller.start_path(o,req,resp);assert not resp.accepted
    req.gripper_position=opening
    Controller.start_path(o,req,resp);assert resp.accepted
    Controller.start_jog(o,NS(joint_name='J1',target=q[1]+.01),resp)
    assert not resp.accepted and o.path.active
    Controller.release_hold(o,NS(),resp);assert not resp.success
    assert not sent


def test_cancel_path_holds_actual_and_keeps_gripper_target(monkeypatch):
    o,q,clock,sent,tick,opening=path_runtime(monkeypatch)
    resp=NS();Controller.start_path(o,NS(positions=q+q,times=[0.,1.],
        gripper_position=opening,plan_id='cancel'),resp)
    grip=o.gripper_target
    Controller.cancel_path(o,NS(),resp)
    assert resp.success and o.path.state=='cancelled'
    assert o.target==pytest.approx(q) and o.gripper_target==grip
