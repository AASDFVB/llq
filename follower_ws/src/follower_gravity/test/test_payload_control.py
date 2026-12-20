from types import SimpleNamespace as NS
import pytest
from follower_gravity.controller import Controller
from test_persistent_hold import runtime


def test_cli_payload_attach_ramps_and_detaches(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.cfg['operation_mode']='cli'
    o.payload_cfg={'mass_kg': 2.2, 'com_in_frame_m': [0.0,0.0,0.0],
                   'frame':'j5_Link','transition_seconds':0.5}
    o.payload_transition=0.5
    o.payload_attached=False
    o.payload_scale=0.0
    o.payload_last_tick=clock[0]
    o.payload_gravity_gains=[0.0,1.15,1.0,1.2,1.0,0.0]
    o.model.compute_parts.return_value=([0.0]*6,[0.0]*6)
    o.path=None
    resp=NS()
    Controller.set_payload_attached(o,NS(data=True),resp)
    assert resp.success and o.payload_attached and o.payload_scale==0.0
    o.model.compute_parts.reset_mock()
    tick()
    assert o.payload_scale==pytest.approx(.02)
    assert o.model.compute_parts.called
    for _ in range(60):tick()
    assert o.payload_scale==pytest.approx(1.0)
    Controller.set_payload_attached(o,NS(data=False),resp)
    assert resp.success and not o.payload_attached
    tick()
    assert o.payload_scale==pytest.approx(.98)
    for _ in range(60):tick()
    assert o.payload_scale==pytest.approx(0.0)


def test_payload_attach_requires_active_healthy_and_no_motion(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.cfg['operation_mode']='cli'
    o.payload_cfg={'mass_kg': 2.2, 'com_in_frame_m': [0,0,0], 'frame':'j5_Link'}
    o.payload_transition=.5;o.payload_attached=False;o.payload_scale=0.0;o.payload_last_tick=clock[0]
    o.payload_gravity_gains=[0.0,1.15,1.0,1.2,1.0,0.0]
    o.path=None
    o.active=False
    resp=NS();Controller.set_payload_attached(o,NS(data=True),resp)
    assert not resp.success and not o.payload_attached
    o.active=True;o.home=NS(active=True,cancel=lambda reason: None)
    Controller.set_payload_attached(o,NS(data=True),resp)
    assert not resp.success and not o.payload_attached
    o.home=NS(active=False,cancel=lambda reason: None)
    Controller.stop(o)
    assert not o.payload_attached and o.payload_scale==0.0


def test_viser_payload_switch_and_gripper_interlock(monkeypatch):
    from test_controller_path import path_runtime

    o, q, clock, sent, tick, opening = path_runtime(monkeypatch)
    o.hold_enabled = True
    o.payload_cfg = {'mass_kg': 2.2}
    o.payload_scale = 0.
    o.payload_attached = False
    resp = NS()
    Controller.set_payload_attached(o, NS(data=True), resp)
    assert resp.success and o.payload_attached
    Controller.start_jog(o, NS(joint_name='J2', target=q[2]+.01), resp)
    assert not resp.accepted and 'transition' in resp.reason
    o.payload_scale = 1.
    Controller.start_jog(o, NS(joint_name='J6L', target=opening-.001), resp)
    assert not resp.accepted and 'payload' in resp.reason
    Controller.start_jog(o, NS(joint_name='J2', target=q[2]+.01), resp)
    assert resp.accepted
    Controller.set_payload_attached(o, NS(data=False), resp)
    assert not resp.success and o.payload_attached
