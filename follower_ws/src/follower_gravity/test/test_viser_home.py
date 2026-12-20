from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
from follower_gravity.controller import Controller
from test_persistent_hold import runtime


def test_viser_home_preserves_gripper_and_uses_controller_gains(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.gripper_on=True
    o.gripper_home=Mock(active=False)
    o.gripper_target=.7
    o.cfg['controller']['kp']=[9.]*6
    o.cfg['controller']['kd']=[.7]*6
    response=NS()
    Controller.start_home(o,NS(),response)
    assert response.success
    assert not o.home_release_pending and o.hold_enabled
    o.gripper_home.start.assert_not_called()
    assert o.gripper_target==.7
    assert o.home.duration==pytest.approx(max(1.,1.875*max(map(abs,q))/o.cfg['home']['max_velocity']))
    # Check arm execution without requiring a fake seventh feedback source.
    o.gripper_on=False;o.gripper_home=None
    tick()
    for i,a in enumerate(o.axes):
        assert sent[i]['kp']==pytest.approx(9/a['ratio']**2)
        assert sent[i]['kd']==pytest.approx(.7/a['ratio']**2)
    for _ in range(300):
        q[:]=o.target
        tick()
        if not o.home.active:break
    assert o.home.state=='succeeded' and o.hold_enabled
    assert o.target==[0.]*6
    tick()
    assert all(v['kp']>0 for v in sent.values())
