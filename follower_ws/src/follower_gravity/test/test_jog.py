from pathlib import Path
import yaml
import pytest
from follower_gravity.jog import Jog


def fixture():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())
    return Jog(c['jog'],c['joints'],c['gripper_hold'])


def test_one_axis_eased_target_and_completion():
    j=fixture();j.start('J2',.05,0,[0.]*6,0.)
    assert j.active and j.axis=='J2'
    assert j.step(0.,0.,0.)==0.
    assert j.step(.025,0.,j.duration/2)==pytest.approx(.025)
    t=j.duration
    for k in range(30):j.step(.05,0.,t+(k+1)*.01)
    assert j.state=='succeeded'


def test_other_axis_and_gripper_limits():
    j=fixture()
    for axis,target in (('J0',1.),('J6L',-.02),('J9',0.)):
        with pytest.raises(ValueError):j.start(axis,target,0,[0.]*6,0.)
    j.start('J6L',-.002,0,[0.]*6,0.)
    assert j.axis=='J6L'
    with pytest.raises(ValueError):j.start('J1',.01,0,[0.]*6,0.)


def test_tracking_and_timeout_fail_closed():
    j=fixture();j.start('J1',.04,0,[0.]*6,0.)
    with pytest.raises(ValueError, match='Jog tracking error exceeded'):
        j.step(.5,.03,.01)
    assert j.state=='cancelled'
    diag=j.tracking_fault
    assert diag['axis']=='J1' and diag['position_unit']=='rad'
    assert diag['measured_position']==.5 and diag['measured_velocity']==.03
    assert diag['target_minus_measured']==pytest.approx(diag['trajectory_target']-.5)
    assert abs(diag['target_minus_measured'])>diag['tracking_limit']
    j.start('J1',.04,1,[0.]*6,0.)
    assert j.tracking_fault is None
    for k in range(800):
        if j.step(0.,0.,1+(k+1)*.01) is None:break
    assert j.state=='not_reached'


def test_viser_cumulative_goal_is_single_bounded_smooth_trajectory():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.viser.yaml').read_text())
    j=Jog(c['jog'],c['joints'],c['gripper_hold'])
    j.start('J1',.4,0,[0.]*6,0.)
    assert j.goal==.4 and j.duration==pytest.approx(1.875*.4/.08)
    assert j.step(.2,0.,j.duration/2)==pytest.approx(.2)
    j.cancel()
    import math
    j.start('J1',math.pi/3,0,[0.]*6,0.)
    assert j.duration==pytest.approx(1.875*(math.pi/3)/.08)
    assert j.duration<30.
    j.cancel()
    with pytest.raises(ValueError):j.start('J1',math.pi/3+.001,0,[0.]*6,0.)
    j.cfg['max_duration']=1.
    with pytest.raises(ValueError):j.start('J1',.4,0,[0.]*6,0.)


def test_viser_gripper_cumulative_travel_bound():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.viser.yaml').read_text())
    j=Jog(c['jog'],c['joints'],c['gripper_hold'])
    j.start('J6L',-.009,0,[0.]*6,0.)
    assert j.goal==-.009
    j.cancel()
    with pytest.raises(ValueError):j.start('J6L',-.011,0,[0.]*6,0.)
