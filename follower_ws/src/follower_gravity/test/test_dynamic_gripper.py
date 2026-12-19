from pathlib import Path
import numpy as np
from follower_gravity.model import GravityModel


def test_measured_gripper_matches_fixed_model_at_same_opening():
    path=Path(__file__).parents[2]/'follower_description/urdf/follower.urdf'
    live=GravityModel(path)
    q=[0.,-.4,.3,.2,.1,.2]
    for x in (0.,-.029,-.058):
        fixed=GravityModel(path,gripper_position=x)
        assert np.allclose(live.compute(q,gripper_position=x),fixed.compute(q))
