from pathlib import Path
import copy
import pytest
import yaml
from follower_gravity.configuration import compose


def profile():
    return yaml.safe_load((Path(__file__).parents[1] / 'config/gravity.yaml').read_text())


def test_plain_profile():
    p = compose(profile())
    assert p['ratios'] == [2., 1., 2., 1., 1., 1.]
    assert p['directions'] == [1., 1., 1., 1., -1., -1.]
    assert len(p['joint_torque_limits']) == 6


def test_j6_cannot_silently_enter_dynamics():
    cfg = profile()
    cfg['joints'][6]['modeled'] = True
    with pytest.raises(ValueError): compose(cfg)
