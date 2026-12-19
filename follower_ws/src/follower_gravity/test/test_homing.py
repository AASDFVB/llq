from pathlib import Path
import pytest
import yaml
from follower_gravity.homing import Homing


def planner():
    c=yaml.safe_load((Path(__file__).parents[1]/'config/follower.gravity.yaml').read_text())
    return Homing(c['home'],c['joints'])


def test_smooth_velocity_and_measured_arrival():
    h=planner();q0=[.3]*6;h.start(q0,[0.]*6,0)
    q=q0;last=q0
    for i in range(1,1000):
        target=h.step(q,[0.]*6,i*.01)
        if target is None:break
        assert max(abs(a-b)/.01 for a,b in zip(target,last))<=h.cfg['max_velocity']+1e-5
        q=last=target
    assert h.state=='succeeded'
    assert max(map(abs,q))<.03


def test_not_reached_is_not_success_and_returns_without_throwing():
    h=planner();h.start([.05]*6,[0.]*6,0)
    for i in range(1,1000):
        target=h.step([.05]*6,[0.]*6,i*.01)
        if target is None:break
    assert h.state=='not_reached'


def test_cancel_and_tracking_error():
    h=planner();h.start([.1]*6,[0.]*6,0);h.cancel();assert not h.active
    h.start([.1]*6,[0.]*6,0)
    with pytest.raises(ValueError):h.step([1.]*6,[0.]*6,.01)
    assert h.state=='cancelled'


def test_motion_nonfinite_and_invalid_speed_refused():
    h=planner()
    with pytest.raises(ValueError):h.start([0.]*6,[.1]*6,0)
    with pytest.raises(ValueError):h.start([float('nan')]*6,[0.]*6,0)
    h.cfg['max_velocity']=.8
    with pytest.raises(ValueError):Homing(h.cfg,[dict(ratio=1,lower=-3,upper=3)]*6)


def test_duration_matches_leader():
    h=planner()
    for q in (.01, .3, 1., 2.9):
        h.start([q]*6,[0.]*6,0)
        assert h.duration == pytest.approx(max(1.,2*q/.75))
        h.cancel()
