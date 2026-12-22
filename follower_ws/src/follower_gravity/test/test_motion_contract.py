from pathlib import Path
import yaml
import pytest
from follower_gravity.motion_contract import load_planning_axes,path_sample,path_times
from follower_gravity.path_motion import PathMotion
from follower_gravity.controller import Controller
from test_persistent_hold import runtime


def test_confirmed_bounds_preserve_calibration_and_limit_server():
    root=Path(__file__).parents[1]/'config'
    c=yaml.safe_load((root/'follower.viser.yaml').read_text())
    axes=load_planning_axes(c['joints'],root/'planning_limits.yaml')
    assert [(a['lower'],a['upper']) for a in axes]==[(-6.28,6.28),(-3.227266,0.087266),(-0.087266,5.987266),(-2.187266,1.427266),(-0.087266,3.227266),(-6.28,6.28)]
    for old,new in zip(c['joints'],axes):
        for key in ('direction','ratio','offset'):assert old[key]==new[key]
    executor=PathMotion(axes)
    q=[0.]*6;bad=q.copy();bad[1]=.1
    with pytest.raises(ValueError,match='bounds'):
        executor.start([q,bad],[0.,1.],q,q,0.,'outside')


def test_jog_uses_controller_gains_even_with_conflicting_legacy_values(monkeypatch):
    o,q,clock,sent,tick=runtime(monkeypatch)
    o.cfg['controller']['kp']=[7.]*6;o.cfg['controller']['kd']=[.8]*6
    o.cfg['jog']['kp']=[99.]*6;o.cfg['jog']['kd']=[3.]*6
    o.jog.start('J2',q[2]+.02,clock[0],q,0.)
    tick()
    for i,a in enumerate(o.axes):
        assert sent[i]['kp']==pytest.approx(7/a['ratio']**2)
        assert sent[i]['kd']==pytest.approx(.8/a['ratio']**2)


def test_shared_evaluator_has_exact_endpoints():
    points=[[0.]*6,[.01]*6,[.02]*6];times=path_times(points)
    assert path_sample(points,times,0.)==points[0]
    assert path_sample(points,times,times[1])==points[1]
    assert path_sample(points,times,times[-1]+1)==pytest.approx(points[-1])
