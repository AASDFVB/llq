import pytest
from follower_gravity.gripper import finger_positions

C = dict(closed_xout=1.856117, open_xout=-1.176564, finger_travel=.058)


def test_endpoints_and_midpoint():
    assert finger_positions(C['closed_xout'], C) == (0., 0.)
    assert finger_positions(C['open_xout'], C) == (-.058, .058)
    assert finger_positions((C['closed_xout']+C['open_xout'])/2, C) == pytest.approx((-.029,.029))


def test_invalid_and_far_outside_rejected():
    for x in (float('nan'), 5., -5.):
        with pytest.raises(ValueError): finger_positions(x,C)
