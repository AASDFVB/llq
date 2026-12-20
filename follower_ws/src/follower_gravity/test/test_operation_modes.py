from pathlib import Path
import yaml
import pytest
from follower_gravity.control import validate, load_control_profile
from follower_gravity.controller import Controller
from types import SimpleNamespace as NS


def config(name):
    return yaml.safe_load((Path(__file__).parents[1]/'config'/name).read_text())


def test_profiles_separate_gains_not_calibration():
    cli=validate(config('follower.gravity.yaml'))
    ui=validate(config('follower.viser.yaml'))
    assert cli['operation_mode']=='cli' and ui['operation_mode']=='viser'
    # Effort limits are operator-owned per mode; calibration must still agree.
    for a,b in zip(cli['joints'],ui['joints']):
        for key in ('name','motor_id','feedback_id','direction','ratio','offset',
                    'p_max','v_max','t_max','lower','upper'):
            assert a[key]==b[key]
    assert cli['controller']['gravity_gains']==ui['controller']['gravity_gains']
    assert len(cli['controller']['kp'])==6 and all(k>=0 for k in cli['controller']['kp'])
    # Commissioning gains are operator-owned; test mode semantics, not a tuning snapshot.
    assert len(ui['controller']['kp'])==6 and all(k>0 for k in ui['controller']['kp'])
    assert cli['gripper_hold']['kp']==0 and ui['gripper_hold']['kp']>0


def test_cli_rejects_jog_without_io():
    cli=NS(cfg=config('follower.gravity.yaml'))
    resp=NS();Controller.start_jog(cli,NS(),resp)
    assert not resp.accepted


def test_cli_accepts_independent_arm_position_stiffness():
    c=config('follower.gravity.yaml');c['controller']['kp']=[0.,50.,10.,0.,20.,0.]
    assert validate(c)['controller']['kp']==[0.,50.,10.,0.,20.,0.]
    c['gripper_hold']['kp']=1.
    with pytest.raises(ValueError):validate(c)


def test_viser_reuses_cli_tuning_without_changing_cli_or_jog_speed():
    path=Path(__file__).parents[1]/'config'
    cli=load_control_profile(path/'follower.gravity.yaml')
    ui=load_control_profile(path/'follower.viser.yaml')
    assert ui['operation_mode']=='viser'
    assert ui['controller']['gravity_gains']==cli['controller']['gravity_gains']
    assert ui['payload']==cli['payload']
    assert ui['controller']['kp']==cli['home']['kp']
    assert ui['controller']['kd']==cli['home']['kd']
    assert ui['jog']['max_velocity']==config('follower.viser.yaml')['jog']['max_velocity']
    assert ui['gripper_hold']['closed_xout']==cli['gripper_hold']['closed_xout']
    assert ui['gripper_hold']['open_xout']==cli['gripper_hold']['open_xout']
    assert ui['gripper_hold']['kp']==cli['jog']['gripper_kp']
