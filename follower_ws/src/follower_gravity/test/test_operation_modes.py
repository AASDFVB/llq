from pathlib import Path
import yaml
import pytest
from follower_gravity.control import validate
from follower_gravity.controller import Controller
from types import SimpleNamespace as NS


def config(name):
    return yaml.safe_load((Path(__file__).parents[1]/'config'/name).read_text())


def test_profiles_separate_gains_not_calibration():
    cli=validate(config('follower.gravity.yaml'))
    ui=validate(config('follower.viser.yaml'))
    assert cli['operation_mode']=='cli' and ui['operation_mode']=='viser'
    assert cli['joints']==ui['joints']
    assert cli['controller']['gravity_gains']==ui['controller']['gravity_gains']
    assert cli['controller']['kp']==[0.]*6
    assert ui['controller']['kp']==[20.]*6
    assert cli['gripper_hold']['kp']==0 and ui['gripper_hold']['kp']==1


def test_cli_rejects_jog_and_viser_rejects_home_without_io():
    cli=NS(cfg=config('follower.gravity.yaml'))
    resp=NS();Controller.start_jog(cli,NS(),resp)
    assert not resp.accepted
    ui=NS(cfg=config('follower.viser.yaml'))
    Controller.start_home(ui,NS(),resp)
    assert not resp.success


def test_cli_cannot_silently_enable_normal_position_stiffness():
    c=config('follower.gravity.yaml');c['controller']['kp'][0]=1.
    with pytest.raises(ValueError):validate(c)
