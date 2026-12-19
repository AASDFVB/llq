import math
from pathlib import Path
import yaml
import pytest
from follower_gravity.control import validate, command


def cfg():
    return yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())


def test_default_is_inactive_safe_profile():
    c=validate(cfg())
    assert len(c['joints'])==6
    assert len(c['controller']['gravity_gains'])==6
    assert all(a['motor_id']!=7 for a in c['joints'])


def test_ratio_pd_and_ff_power_consistency():
    a=cfg()['joints'][0];a['effort_limit']=10.;a['direction']=-1
    out=command(a,0.,.2,.1,2.,8.,4.,1.,1.)
    assert out['kp']==2.
    assert out['kd']==1.
    assert out['tau']==-1.
    motor_velocity=-2*.2
    assert out['tau']*motor_velocity==pytest.approx(2*.2)


def test_bounds_and_total_effort_are_not_bypassed():
    a=cfg()['joints'][0]
    a['effort_limit']=3.5
    outside=a['upper']+1.
    with pytest.raises(ValueError):command(a,outside,0.,outside,0.,0.,0.,1.,1.)
    with pytest.raises(ValueError):command(a,0.,0.,1.,0.,10.,0.,1.,1.)
    with pytest.raises(ValueError):command(a,math.nan,0.,0.,0.,0.,0.,1.,1.)


def test_motor7_control_is_forbidden():
    c=cfg();c['joints'][5]['motor_id']=7
    with pytest.raises(ValueError): validate(c)
