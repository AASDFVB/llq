"""Offline admission tests: these tests never import ROS or open a CAN bus."""
import copy
import math

import pytest

from follower_gravity.gripper_hold import hold_command, validate_gripper


@pytest.fixture
def cfg():
    return dict(motor_id=7, feedback_id=23, p_max=12.5664, v_max=30.,
                t_max=10., closed_xout=1.856117, open_xout=-1.176564,
                finger_travel=.058, kp=2., kd=.1, effort_limit=2., enabled=True)


def command(cfg, **changes):
    values = dict(pm=.4, xout=.3, velocity=0., target_pm=.4, ramp=1.)
    values.update(changes)
    return hold_command(cfg, **values)


def test_validation_is_pure_and_accepts_disabled_and_low_gains(cfg):
    before = copy.deepcopy(cfg)
    assert validate_gripper(cfg) is cfg
    assert cfg == before
    cfg.update(enabled=False, kp=0., kd=0.)
    assert validate_gripper(cfg) is cfg
    with pytest.raises(ValueError, match='disabled'):
        command(cfg)


@pytest.mark.parametrize('key,value', [
    ('motor_id', 6), ('motor_id', 7.), ('feedback_id', 22),
    ('feedback_id', 23.), ('enabled', 1), ('enabled', 'false'),
    ('p_max', 0.), ('v_max', -1.), ('t_max', 0.), ('finger_travel', 0.),
    ('kp', -1.), ('kp', 500.001), ('kd', -1.), ('kd', 5.001),
    ('effort_limit', 0.), ('effort_limit', 10.001),
])
def test_invalid_configuration(cfg, key, value):
    cfg[key] = value
    with pytest.raises(ValueError):
        validate_gripper(cfg)


@pytest.mark.parametrize('key', ['p_max', 'v_max', 't_max', 'closed_xout',
                                'open_xout', 'finger_travel', 'kp', 'kd',
                                'effort_limit'])
@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, True, '1'])
def test_nonfinite_or_nonnumeric_configuration(cfg, key, value):
    cfg[key] = value
    with pytest.raises(ValueError):
        validate_gripper(cfg)


def test_missing_configuration_and_identical_endpoints(cfg):
    for key in tuple(cfg):
        incomplete = dict(cfg)
        del incomplete[key]
        with pytest.raises(ValueError):
            validate_gripper(incomplete)
    cfg['open_xout'] = cfg['closed_xout']
    with pytest.raises(ValueError):
        validate_gripper(cfg)
    with pytest.raises(ValueError):
        validate_gripper(None)


def test_mit_gain_and_effort_boundaries(cfg):
    cfg.update(kp=500., kd=5., effort_limit=cfg['t_max'])
    assert validate_gripper(cfg) is cfg
    assert command(cfg)['kp'] == 500.


@pytest.mark.parametrize('key', ['pm', 'xout', 'velocity', 'target_pm', 'ramp'])
@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, True, '1'])
def test_nonfinite_or_nonnumeric_input(cfg, key, value):
    with pytest.raises(ValueError):
        command(cfg, **{key: value})


@pytest.mark.parametrize('ramp', [-.00001, 1.00001])
def test_ramp_rejected_not_silently_clamped(cfg, ramp):
    with pytest.raises(ValueError, match='ramp'):
        command(cfg, ramp=ramp)


@pytest.mark.parametrize('reverse', [False, True])
def test_xout_absolute_radian_tolerance_both_endpoint_orders(cfg, reverse):
    if reverse:
        cfg['closed_xout'], cfg['open_xout'] = cfg['open_xout'], cfg['closed_xout']
    lower = min(cfg['closed_xout'], cfg['open_xout']) - .02
    upper = max(cfg['closed_xout'], cfg['open_xout']) + .02
    for xout in (lower, upper, cfg['closed_xout'], cfg['open_xout']):
        assert command(cfg, xout=xout)['position'] == .4
    for xout in (lower - 1.e-8, upper + 1.e-8):
        with pytest.raises(ValueError, match='XOUT'):
            command(cfg, xout=xout)


@pytest.mark.parametrize('sign', [-1, 1])
def test_pm_and_velocity_mit_boundaries(cfg, sign):
    cfg.update(kp=0., kd=0.)
    assert command(cfg, pm=sign*cfg['p_max'], target_pm=sign*cfg['p_max'],
                   velocity=sign*cfg['v_max'])['tau'] == 0.
    for key, limit in (('pm', 'p_max'), ('target_pm', 'p_max'), ('velocity', 'v_max')):
        with pytest.raises(ValueError):
            command(cfg, **{key: sign*(cfg[limit]+1.e-8)})


@pytest.mark.parametrize('sign', [-1, 1])
def test_pd_effort_both_signs_exact_limit_and_excess(cfg, sign):
    # kp*error - kd*velocity = +/-2 exactly at the configured limit.
    assert command(cfg, pm=0., target_pm=sign*.75,
                   velocity=-sign*5.)['tau'] == 0.
    with pytest.raises(ValueError, match='PD'):
        command(cfg, pm=0., target_pm=sign*.75001, velocity=-sign*5.)
    # Damping alone must be included even when position error is zero.
    with pytest.raises(ValueError, match='PD'):
        command(cfg, velocity=sign*20.001)


def test_hold_latches_pm_without_jump_or_gravity_feedforward(cfg):
    before = copy.deepcopy(cfg)
    for ramp in (0., .25, .5, 1.):
        result = command(cfg, pm=1.3, target_pm=1.3, xout=-.7, ramp=ramp)
        assert result == dict(position=1.3, velocity=0., kp=ramp*2.,
                              kd=ramp*.1, tau=0.)
    # Neither later PM feedback nor changing XOUT relatches the target.
    assert command(cfg, pm=1.2, target_pm=1.3, xout=1.)['position'] == 1.3
    assert cfg == before


def test_effort_admission_uses_ramped_gains_and_revalidates_config(cfg):
    assert command(cfg, pm=0., target_pm=2., ramp=.5)['kp'] == 1.
    assert command(cfg, pm=0., target_pm=2., ramp=0.)['kp'] == 0.
    with pytest.raises(ValueError, match='PD'):
        command(cfg, pm=0., target_pm=2., ramp=1.)
    cfg['kp'] = 501.
    with pytest.raises(ValueError, match='MIT'):
        command(cfg, ramp=0.)
