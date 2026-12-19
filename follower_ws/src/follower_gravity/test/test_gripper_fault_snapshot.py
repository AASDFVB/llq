from pathlib import Path
import yaml
import pytest
from follower_gravity.gripper_home import GripperHome


def test_tracking_fault_keeps_pre_fault_target_and_pd_evidence():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())
    g=c['gripper_hold'];h=GripperHome(c['gripper_home'],g)
    pm=g['open_xout'];h.start(pm,pm,0.,0.,0.)
    with pytest.raises(ValueError,match='tracking error'):
        for i in range(30000):h.step(pm,0.,i*.01)
    d=h.last_diagnostic
    assert abs(d['error'])>.15
    assert d['pm']==pm
    assert d['target_pm']-d['pm']==pytest.approx(d['error'])
    assert d['estimated_pd']==pytest.approx(d['kp']*d['error'])
    assert d['effort_limit']==c['gripper_home']['effort_limit']
