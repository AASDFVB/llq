"""Fail-closed motor-7 hold admission, with no I/O or gravity feedforward.

PM and XOUT are deliberately separate coordinates: the latched PM target is
sent unchanged, while the measured XOUT only checks the calibrated travel.
All gains and effort limits are motor-side MIT quantities.
"""
import math
from collections.abc import Mapping
from numbers import Real


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite number')
    return value


def validate_gripper(cfg):
    """Validate a gripper configuration and return it without modifying it.

    Disabled configurations are valid, but cannot produce a hold command.
    Zero/low gains are allowed; no minimum holding stiffness is imposed.
    """
    if not isinstance(cfg, Mapping):
        raise ValueError('Gripper configuration must be a mapping')
    required = ('motor_id', 'feedback_id', 'p_max', 'v_max', 't_max',
                'closed_xout', 'open_xout', 'finger_travel', 'kp', 'kd',
                'effort_limit', 'enabled')
    if any(key not in cfg for key in required):
        raise ValueError('Missing gripper configuration parameter')
    if (type(cfg['motor_id']) is not int or cfg['motor_id'] != 7 or
            type(cfg['feedback_id']) is not int or cfg['feedback_id'] != 23):
        raise ValueError('Gripper requires motor_id 7 and feedback_id 23')
    if type(cfg['enabled']) is not bool:
        raise ValueError('Gripper enabled must be bool')
    for key in required[2:-1]:
        _finite(cfg[key], key)
    if any(cfg[key] <= 0 for key in ('p_max', 'v_max', 't_max', 'finger_travel')):
        raise ValueError('Gripper ranges and finger travel must be positive')
    if cfg['closed_xout'] == cfg['open_xout']:
        raise ValueError('Gripper XOUT endpoints must be distinct')
    if not 0 <= cfg['kp'] <= 500 or not 0 <= cfg['kd'] <= 5:
        raise ValueError('Gripper gains outside MIT ranges')
    if not 0 < cfg['effort_limit'] <= cfg['t_max']:
        raise ValueError('Gripper effort limit must be positive and <= t_max')
    return cfg


def hold_command(cfg, pm, xout, velocity, target_pm, ramp):
    """Return a bounded PD hold command, or raise ValueError before sending.

    ``target_pm`` is the externally latched PM position; this function never
    relatches it or substitutes an XOUT-derived target. The 0.02 tolerance is
    an absolute angle in radians, not a fraction of calibrated travel.
    """
    validate_gripper(cfg)
    if not cfg['enabled']:
        raise ValueError('Gripper hold is disabled')
    for name, value in (('pm', pm), ('xout', xout), ('velocity', velocity),
                        ('target_pm', target_pm), ('ramp', ramp)):
        _finite(value, name)
    if not 0 <= ramp <= 1:
        raise ValueError('Gripper ramp must be in [0, 1]')
    if abs(pm) > cfg['p_max'] or abs(target_pm) > cfg['p_max']:
        raise ValueError('Gripper PM position outside MIT range')
    if abs(velocity) > cfg['v_max']:
        raise ValueError('Gripper velocity outside MIT range')
    lower = min(cfg['closed_xout'], cfg['open_xout']) - .02
    upper = max(cfg['closed_xout'], cfg['open_xout']) + .02
    if not lower <= xout <= upper:
        raise ValueError('Gripper XOUT outside measured endpoint range')
    kp, kd = ramp * cfg['kp'], ramp * cfg['kd']
    effort = kp * (target_pm - pm) - kd * velocity
    if not math.isfinite(effort) or abs(effort) > cfg['effort_limit']:
        raise ValueError('Estimated gripper PD exceeds effort limit')
    return dict(position=target_pm, velocity=0., kp=kp, kd=kd, tau=0.)
