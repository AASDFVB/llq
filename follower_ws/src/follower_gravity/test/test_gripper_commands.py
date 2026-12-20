from pathlib import Path
from types import SimpleNamespace as NS
import yaml
import pytest
from follower_gravity.controller import Controller
from follower_gravity.gripper_home import GripperHome
from test_controller_path import path_runtime


def cli_runtime(monkeypatch):
    o,q,clock,sent,tick,opening=path_runtime(monkeypatch)
    cli=yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())
    o.cfg['operation_mode']='cli'
    o.gripper=dict(cli['gripper_hold'])
    o.gripper_on=True
    o.gripper_shift=.01
    o.gripper_target=1.0
    o.hold_enabled=False
    o.gripper_home=None
    cmd=dict(cli['gripper_home'])
    cmd.update(kp=cli['jog']['gripper_kp'],kd=cli['jog']['gripper_kd'],
               effort_limit=cli['jog']['gripper_effort_limit'])
    o.gripper_command_cfg=cmd
    o.gripper_command=GripperHome(cmd,o.gripper)
    o.gripper_cli_hold=False
    o.gripper_cli_command=''
    o.path=None
    o.first_fault=None
    o.last_gripper_command=None
    o.samples[6]['raw_position']=1.0
    return o,clock,tick,cli


def test_gripper_grip_holds_current_opening_with_jog_gripper_gains(monkeypatch):
    o,clock,tick,cli=cli_runtime(monkeypatch)
    resp=NS(success=False,message='',accepted=False,reason='')
    Controller.start_gripper_command(o,'grip',resp,target_xout=1.01)
    assert resp.accepted and o.gripper_cli_hold and o.gripper_target==pytest.approx(1.0)
    tick()
    assert o.last_gripper_command['target_pm']==pytest.approx(1.0)
    assert o.last_gripper_command['kp']==pytest.approx(cli['jog']['gripper_kp'])
    assert o.last_gripper_command['kd']==pytest.approx(cli['jog']['gripper_kd'])
    assert o.gripper_command.active is False


def test_gripper_open_and_close_use_endpoint_targets(monkeypatch):
    o,clock,tick,cli=cli_runtime(monkeypatch)
    resp=NS(success=False,message='',accepted=False,reason='')
    Controller.start_gripper_command(o,'open',resp)
    assert resp.success and o.gripper_command.active
    assert o.gripper_command.target_xout==pytest.approx(o.gripper['open_xout'])
    Controller.cancel_gripper(o,NS(),resp)
    assert resp.success and o.gripper_cli_hold and not o.gripper_command.active
    Controller.cancel_gripper(o,NS(),resp)
    assert resp.success and not o.gripper_cli_hold
    Controller.start_gripper_command(o,'close',resp)
    assert resp.success and o.gripper_command.target_xout==pytest.approx(o.gripper['closed_xout'])


def test_gripper_commands_are_cli_only_and_require_idle_active(monkeypatch):
    o,clock,tick,cli=cli_runtime(monkeypatch)
    resp=NS(success=False,message='',accepted=False,reason='')
    o.cfg['operation_mode']='viser'
    Controller.start_gripper_command(o,'grip',resp,target_xout=1.01)
    assert not resp.accepted
    o.cfg['operation_mode']='cli';o.active=False
    Controller.start_gripper_command(o,'grip',resp,target_xout=1.01)
    assert not resp.accepted
    o.active=True;o.home=NS(active=True)
    Controller.start_gripper_command(o,'grip',resp,target_xout=1.01)
    assert not resp.accepted


def test_gripper_grip_moves_to_requested_xout_and_rejects_outside(monkeypatch):
    o,clock,tick,cli=cli_runtime(monkeypatch)
    resp=NS(success=False,message='',accepted=False,reason='')
    target=o.gripper['closed_xout']-0.2
    Controller.start_gripper_command(o,'grip',resp,target_xout=target)
    assert resp.accepted and o.gripper_command.active
    assert o.gripper_command.target_xout==pytest.approx(target)
    Controller.cancel_gripper(o,NS(),NS())
    Controller.start_gripper_command(o,'grip',resp,target_xout=o.gripper['open_xout']-.01)
    assert not resp.accepted and not o.gripper_command.active


def test_gripper_home_accepts_explicit_open_endpoint():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())
    g=c['gripper_hold'];h=GripperHome(c['gripper_home'],g)
    h.start(g['closed_xout']-.1,0.,0.,0.,0.,goal_xout=g['open_xout'])
    assert h.goal==pytest.approx(g['open_xout'])
    with pytest.raises(ValueError):
        h.start(g['closed_xout']-.1,0.,0.,0.,0.,goal_xout=g['open_xout']-.1)


def test_payload_home_keeps_gripper_and_payload(monkeypatch):
    o,clock,tick,cli=cli_runtime(monkeypatch)
    o.payload_cfg=cli['payload'];o.payload_attached=True;o.payload_scale=1.
    o.payload_gravity_gains=cli['payload']['gravity_gains']
    o.model.compute_parts.return_value=([0.]*6,[0.]*6)
    o.gripper_cli_hold=True;o.gripper_cli_command='grip'
    o.gripper_target=1.
    resp=NS();Controller.start_payload_home(o,NS(),resp)
    assert resp.success and o.home.active
    assert not o.gripper_command.active
    assert o.payload_home_active and o.gripper_target==1.
    tick()
    assert o.payload_scale==1. and o.last_gripper_command['target_pm']==1.
    Controller.set_payload_attached(o,NS(data=False),resp)
    assert not resp.success and o.payload_attached
    Controller.cancel_gripper(o,NS(),resp)
    assert not resp.success and o.gripper_cli_hold
    Controller.cancel_home(o,NS(),resp)
    assert resp.success and not o.payload_home_active
    assert o.gripper_target==1. and o.payload_attached and o.gripper_cli_hold


def test_payload_home_requires_full_compensation_and_grip(monkeypatch):
    o,clock,tick,cli=cli_runtime(monkeypatch)
    resp=NS();Controller.start_payload_home(o,NS(),resp)
    assert not resp.success
    o.payload_attached=True;o.payload_scale=.5
    Controller.start_payload_home(o,NS(),resp);assert not resp.success
    o.payload_scale=1.
    Controller.start_payload_home(o,NS(),resp);assert not resp.success
