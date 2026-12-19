from types import SimpleNamespace as NS
import pytest
from follower_gravity.controller import Controller
from follower_gravity.homing import Homing
from follower_gravity.gripper_home import GripperHome
from test_controller_lifecycle import fixture
import time


@pytest.mark.parametrize('arm_position,gripper_delta',[(.05,.5),(.4,.2),(2.,.01)])
def test_arm_and_gripper_keep_independent_durations(arm_position,gripper_delta):
    o=fixture();o.active=True;o.cfg['operation_mode']='cli';o.jog=None
    o.start=time.monotonic()-10;o.healthy=lambda enabled:True
    o.home=Homing(o.cfg['home'],o.axes)
    o.gripper=dict(o.cfg['gripper_hold']);o.gripper_home=GripperHome(o.cfg['gripper_home'],o.gripper)
    o.gripper_on=True;o.gripper_shift=.01
    pm=o.gripper['closed_xout']-o.gripper_shift-gripper_delta
    o.samples={i:dict(raw_position=(arm_position-a['offset'])*a['direction']*a['ratio'],
                     velocity=0.) for i,a in enumerate(o.axes)}
    o.samples[6]=dict(raw_position=pm,velocity=0.)
    natural_arm=max(1.,1.875*abs(arm_position)/o.cfg['home']['max_velocity'])
    natural_grip=max(1.,1.875*gripper_delta/o.cfg['gripper_home']['max_velocity'])
    response=NS();Controller.start_home(o,NS(),response)
    assert response.success
    assert o.home.started==o.gripper_home.started
    assert o.home.duration==pytest.approx(natural_arm)
    assert o.gripper_home.duration==pytest.approx(natural_grip)
    assert 1.875*gripper_delta/o.gripper_home.duration<=o.cfg['gripper_home']['max_velocity']
    halfway=o.home.started+o.home.duration/2
    assert o.home.step([arm_position/2]*6,[0.]*6,halfway)==pytest.approx([arm_position/2]*6)
    grip_halfway=o.gripper_home.started+o.gripper_home.duration/2
    assert o.gripper_home.step(pm+gripper_delta/2,0.,grip_halfway)==pytest.approx(pm+gripper_delta/2)
