"""Offline controller callbacks with fake bus; never opens a CAN device."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import time
from pathlib import Path
import yaml
from follower_gravity.controller import Controller
from follower_gravity.jog import Jog


def fixture():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())
    o=NS(cfg=c,axes=c['joints'],active=False,fault='',samples={},shift=[0.]*6,
         target=[0.]*6,bus=Mock(),model=Mock(),js=Mock(),status=Mock(),gripper_on=False)
    o.position=lambda i,s: Controller.position(o,i,s)
    o.healthy=lambda enabled: Controller.healthy(o,enabled)
    o.send=lambda i,v: Controller.send(o,i,v)
    o.probe=lambda: Controller.probe(o)
    o.stop=lambda: Controller.stop(o)
    def poll():
        return {i:dict(raw_position=0.,velocity=0.,torque=0.,error=int(o.active),
                       temperature=25.,stamp=time.monotonic()) for i in range(6)}
    o.bus.poll.side_effect=poll
    def special(code):
        if code==0xfc:o.active=True
        elif code==0xfd:o.active=False
    o.bus.special.side_effect=special
    o.bus.read_register.side_effect=lambda mid,rid:16+mid
    def read_float(mid,reg):
        return {0x15:c['joints'][mid-1]['p_max'],0x16:c['joints'][mid-1]['v_max'],
                0x17:c['joints'][mid-1]['t_max'],0x50:0.,0x51:0.}[reg]
    o.bus.read_float.side_effect=read_float
    o.wait_feedback=lambda enabled: Controller.wait_feedback(o,enabled)
    return o


def test_on_off_controls_six_only():
    o=fixture();r=NS()
    Controller.enable(o,NS(data=True),r)
    assert r.success and o.active
    assert o.bus.special.call_args.args==(0xfc,)
    assert {c.args[0] for c in o.bus.send.call_args_list}==set(range(6))
    Controller.enable(o,NS(data=False),r)
    assert r.success and not o.active


def test_register_failure_never_enables():
    o=fixture();o.bus.read_register.return_value=99;o.bus.read_register.side_effect=None
    r=NS();Controller.enable(o,NS(data=True),r)
    assert not r.success and not o.active and o.fault
    assert not any(c.args[0]==0xfc for c in o.bus.special.call_args_list)


def test_stale_feedback_and_bounds_fail_admission():
    o=fixture();o.samples=o.bus.poll()
    assert o.healthy(False)
    o.samples[0]['stamp']=0
    assert not o.healthy(False)


def test_seven_motor_enable_latches_gripper_and_off_disables_all():
    o=fixture()
    o.gripper=dict(o.cfg['gripper_hold'],enabled=True)
    o.gripper_on=True
    o.gripper_shift=0.
    o.gripper_target=0.
    def poll():
        result={i:dict(raw_position=0.,velocity=0.,torque=0.,error=int(o.active),
                       temperature=25.,stamp=time.monotonic()) for i in range(7)}
        result[6]['raw_position']=1.
        return result
    o.bus.poll.side_effect=poll
    def read(mid,reg):
        a=o.gripper if mid==7 else o.axes[mid-1]
        return {0x15:a['p_max'],0x16:a['v_max'],0x17:a['t_max'],
                0x50:1. if mid==7 else 0.,0x51:1. if mid==7 else 0.}[reg]
    o.bus.read_float.side_effect=read
    o.bus.special.side_effect=lambda code,*args:setattr(o,'active',code==0xfc)
    r=NS();Controller.enable(o,NS(data=True),r)
    assert r.success and o.active and o.gripper_target==1.
    o.bus.gripper_enable.assert_called_once()
    Controller.enable(o,NS(data=False),r)
    assert r.success and not o.active
    assert o.bus.special.call_args.args==(0xfd,range(7))
    o.samples=o.bus.poll();o.samples[0]['raw_position']=100
    assert not o.healthy(False)


def test_jog_request_refuses_inactive_and_interfering_home():
    o=fixture()
    o.jog=Jog(o.cfg['jog'],o.axes,o.cfg['gripper_hold'])
    o.home=NS(active=False)
    o.gripper_home=None
    o.start=time.monotonic()-10
    request=NS(joint_name='J1',target=.01)
    response=NS()
    Controller.start_jog(o,request,response)
    assert not response.accepted and not o.jog.active
    o.active=True
    o.home.active=True
    Controller.start_jog(o,request,response)
    assert not response.accepted and not o.jog.active


def test_jog_request_only_queues_single_axis_and_cancel_restores_measured():
    o=fixture()
    o.cfg['operation_mode']='viser'
    o.jog=Jog(o.cfg['jog'],o.axes,o.cfg['gripper_hold'])
    o.home=NS(active=False)
    o.gripper_home=None
    o.start=time.monotonic()-10
    o.active=True
    o.samples=o.bus.poll()
    for i, axis in enumerate(o.axes):
        o.samples[i]['raw_position']=-axis['offset']*axis['direction']*axis['ratio']
    o.target=[.02]*6
    request=NS(joint_name='J2',target=.01)
    response=NS()
    Controller.start_jog(o,request,response)
    assert response.accepted and o.jog.axis=='J2'
    assert o.target==[.02]*6
    assert o.bus.send.call_count==0
    Controller.start_jog(o,NS(joint_name='J1',target=.01),response)
    assert not response.accepted
    Controller.cancel_jog(o,NS(),response)
    assert response.success and not o.jog.active
    assert o.target==[.02,.02,0.,.02,.02,.02]


def test_jog_rejects_gripper_when_not_enabled_and_bad_axis():
    o=fixture()
    o.jog=Jog(o.cfg['jog'],o.axes,o.cfg['gripper_hold'])
    o.home=NS(active=False)
    o.gripper_home=None
    o.start=time.monotonic()-10
    o.active=True
    o.samples=o.bus.poll()
    response=NS()
    Controller.start_jog(o,NS(joint_name='J6L',target=-.001),response)
    assert not response.accepted
    Controller.start_jog(o,NS(joint_name='J7',target=.01),response)
    assert not response.accepted
