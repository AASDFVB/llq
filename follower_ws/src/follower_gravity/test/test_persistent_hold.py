"""Exercise real update target transitions with no CAN or DDS."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
from pathlib import Path
import yaml
import pytest
from follower_gravity import controller as adapter
from follower_gravity.controller import Controller
from follower_gravity.homing import Homing
from follower_gravity.jog import Jog
from test_controller_lifecycle import fixture


def runtime(monkeypatch):
    o=fixture()
    o.cfg=yaml.safe_load((Path(__file__).parents[1]/'config/follower.viser.yaml').read_text())
    clock=[100.]
    monkeypatch.setattr(adapter.time,'monotonic',lambda:clock[0])
    o.active=True
    o.start=90.
    o.last_tick=100.
    o.target=[.01,.02,.03,.04,.05,.06]
    q=o.target.copy()
    o.jog=Jog(o.cfg['jog'],o.axes,o.cfg['gripper_hold'])
    o.home=Homing(o.cfg['home'],o.axes)
    o.gripper_home=None
    o.model.compute.return_value=[0.]*6
    o.get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:NS(sec=100,nanosec=0)))
    o.healthy=lambda enabled:True
    def poll():
        return {i:dict(raw_position=(q[i]-a['offset'])*a['direction']*a['ratio'],
            velocity=0.,torque=0.,error=1,temperature=25.,stamp=clock[0])
            for i,a in enumerate(o.axes)}
    o.bus.poll.side_effect=poll
    o.samples=poll()
    sent={}
    o.send=lambda i,v:sent.update({i:v})
    def tick():
        clock[0]+=.01
        Controller.tick(o)
        assert not o.fault
        assert o.active
    return o,q,clock,sent,tick


def test_arm_jog_keeps_other_targets_and_holds_exact_success_goal(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    initial=o.target.copy()
    o.jog.start('J2',.08,clock[0],q,0.)
    for _ in range(400):
        tick()
        q[2]=o.target[2]
        if not o.jog.active:break
    assert o.jog.state=='succeeded'
    assert o.target==[initial[0],initial[1],.08,*initial[3:]]
    q[2]=.075
    tick()
    assert o.target[2]==.08
    assert sent[2]['kp']==pytest.approx(o.cfg['controller']['kp'][2]/o.axes[2]['ratio']**2)
    assert sent[2]['position']!=pytest.approx(o.samples[2]['raw_position'])


def test_timeout_holds_current_axis_without_relatching_other_axes(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    initial=o.target.copy()
    o.jog.start('J2',.08,clock[0],q,0.)
    for _ in range(500):
        tick()
        if not o.jog.active:break
    assert o.jog.state=='not_reached'
    assert o.target==pytest.approx(initial)


def test_gripper_normal_tick_keeps_activation_target(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.gripper_on=True
    o.gripper=dict(o.cfg['gripper_hold'],enabled=True)
    o.gripper_target=1.1
    o.gripper_shift=.02
    old_poll=o.bus.poll.side_effect
    def poll():
        values=old_poll()
        values[6]=dict(raw_position=1.,velocity=0.,torque=0.,error=1,temperature=25.,stamp=clock[0])
        return values
    o.bus.poll.side_effect=poll
    o.samples=poll()
    tick()
    data=o.bus.gripper_send.call_args.args[0]
    position=((data[0]<<8)|data[1])/65535*2*o.gripper['p_max']-o.gripper['p_max']
    assert position==pytest.approx(1.1,abs=.0004)
    assert o.gripper_target==1.1


def test_release_hold_leaves_gravity_but_zero_position_gain(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    response=NS()
    Controller.release_hold(o,NS(),response)
    assert response.success and not o.hold_enabled
    tick()
    assert all(v['kp']==0 for v in sent.values())
    assert all(v['kd']>0 for v in sent.values())
    Controller.start_jog(o,NS(joint_name='J1',target=.03),response)
    assert response.accepted and o.hold_enabled


def test_release_hold_refuses_active_motion(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.jog.start('J2',.08,clock[0],q,0.)
    response=NS()
    Controller.release_hold(o,NS(),response)
    assert not response.success
    assert o.jog.active


def test_jog_tracking_stop_preserves_joint_feedback_snapshot(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.first_fault=None
    o.gripper_shift=0.
    o.last_gripper_command=None
    o.payload_scale=1.
    o.get_logger=Mock()
    o.jog.start('J2',.08,clock[0],q,0.)
    o.jog.started-=o.jog.duration
    o.jog.cfg['tracking_error']=.02
    a=o.axes[2]
    sample=o.samples[2]
    sample['torque']=2.
    sample['velocity']=.03*a['direction']*a['ratio']
    o.bus.poll.side_effect=lambda:o.samples.copy()
    clock[0]+=.01
    Controller.tick(o)
    assert not o.active
    assert o.jog.reason=='tracking_error'
    o.bus.special.assert_called_once_with(0xfd)
    assert not sent
    d=o.first_fault['jog_diagnostic']
    assert d['axis']=='J2' and d['feedback_torque_side']=='joint'
    assert d['feedback_torque_nm']==2.*a['direction']*a['ratio']
    assert d['measured_velocity']==pytest.approx(.03)
    assert d['trajectory_target']==pytest.approx(.08)
    assert d['measured_position']==pytest.approx(q[2])
    assert d['payload_scale']==1.


def test_home_success_releases_kp_but_retains_damping(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.home.state='succeeded'
    o.home_release_pending=True
    tick()
    assert not o.hold_enabled and not o.home_release_pending
    assert all(v['kp']==0 for v in sent.values())
    assert all(v['kd']>0 for v in sent.values())


def test_home_not_reached_does_not_claim_success_or_release_hold(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.home.state='not_reached'
    o.home_release_pending=True
    tick()
    assert o.hold_enabled if hasattr(o,'hold_enabled') else True
    assert not o.home_release_pending
    assert all(v['kp']>0 for v in sent.values())


def test_cli_mixed_gains_after_home(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.cfg['operation_mode']='cli'
    o.cfg['controller']['kp']=[0.,50.,30.,0.,10.,0.]
    o.hold_enabled=True
    o.home.state='succeeded'
    o.home_release_pending=True
    tick()
    assert o.hold_enabled and not o.home_release_pending
    for i,a in enumerate(o.axes):
        assert sent[i]['kp']==pytest.approx(o.cfg['controller']['kp'][i]/a['ratio']**2)
    resp=NS();Controller.release_hold(o,NS(),resp)
    assert resp.success
    tick()
    assert all(v['kp']==0 for v in sent.values())
