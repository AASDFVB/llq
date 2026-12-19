"""Two measured XOUT endpoints -> display-only finger travel, metres."""
import math


def finger_positions(raw, cfg):
    closed, opened, travel = (cfg[k] for k in ('closed_xout', 'open_xout', 'finger_travel'))
    if not all(math.isfinite(x) for x in (raw, closed, opened, travel)):
        raise ValueError('Nonfinite gripper calibration')
    if closed == opened or travel <= 0:
        raise ValueError('Invalid gripper endpoints/travel')
    fraction = (raw-closed)/(opened-closed)
    if not -.02 <= fraction <= 1.02:
        raise ValueError('Gripper outside measured endpoint range; no turn guessing')
    displacement = max(0., min(1., fraction))*travel
    return -displacement, displacement
