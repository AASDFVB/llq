"""UI timing matches server evaluator; no web, DDS or hardware needed."""
import importlib.util
from pathlib import Path
import pytest
from follower_gravity.path_motion import PathMotion


def ui_module():
    path=Path(__file__).parents[2]/'follower_bringup/scripts/viser_jog.py'
    spec=importlib.util.spec_from_file_location('path_ui_contract',path)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    return mod


def test_ui_times_and_animation_are_server_compatible():
    ui=ui_module()
    points=[[0.]*6,[.01,.02,0.,0.,0.,0.],[.02,-.01,0.,0.,0.,0.]]
    times=ui.path_times(points)
    executor=PathMotion([dict(lower=-1.,upper=1.)]*6)
    executor.start(points,times,points[0],[0.]*6,0.,'animation')
    actual=points[0]
    for i in range(int(times[-1]/.01)):
        t=i*.01
        target=executor.step(actual,[0.]*6,t)
        assert target==pytest.approx(ui.path_sample(points,times,t))
        actual=target


def test_ui_start_drift_and_invalid_timing_rejected():
    ui=ui_module();values={f'J{i}':0. for i in range(6)};values['J6L']=-.01
    assert ui.path_start_matches(values,[0.]*6,-.01)
    values['J2']=.021
    assert not ui.path_start_matches(values,[0.]*6,-.01)
    with pytest.raises(ValueError):ui.path_times([[0.]*6])
