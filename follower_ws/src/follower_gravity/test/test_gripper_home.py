from pathlib import Path
import pytest
import yaml
from follower_gravity.gripper_home import GripperHome
from follower_gravity.gripper_hold import hold_command


def config():
    return yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())


def test_gripper_hold_keeps_configured_position_gain():
    c=config()['gripper_hold'];c['kp']=1.
    out=hold_command(c,1.,1.,0.,-1.,1.)
    assert out['kp']==c['kp'] and out['position']==-1. and out['tau']==0


def test_closed_home_is_continuous_and_speed_bounded():
    c=config();g=c['gripper_hold'];h=GripperHome(c['gripper_home'],g)
    pm=g['closed_xout']-.05;h.start(pm,pm,0.,0.,0.)
    last=pm
    for i in range(1000):
        target=h.step(pm,0.,i*.01)
        if target is None:break
        assert abs(target-last)<=h.cfg['max_velocity']*.01+1e-6
        pm=last=target
    assert h.state=='succeeded'


def test_cancel_obstruction_and_timeout():
    c=config();g=c['gripper_hold'];h=GripperHome(c['gripper_home'],g)
    h.start(1.,1.,0.,0.,0.);h.cancel();assert not h.active
    h.start(1.,1.,0.,0.,0.)
    with pytest.raises(ValueError):h.step(-1.,0.,.1)
    h=GripperHome(c['gripper_home'],g);h.start(g['closed_xout']-.03,1.,0.,0.,0.)
    for i in range(1000):
        if h.step(g['closed_xout']-.03,0.,i*.01) is None:break
    assert h.state=='not_reached'
