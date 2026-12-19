"""Joint-side PD/FF admission and power-consistent motor conversion, no I/O."""
import math


def validate(cfg):
    if cfg['transport'] != 'socketcan' or cfg.get('control_mode') != 'gravity':
        raise ValueError('Only direct SocketCAN gravity mode supported')
    mode=cfg.get('operation_mode')
    if mode not in ('cli','viser'):
        raise ValueError('operation_mode must explicitly be cli or viser')
    axes = cfg['joints']
    if [a['name'] for a in axes] != [f'J{i}' for i in range(6)]:
        raise ValueError('Control exactly J0..J5, not the gripper')
    if len({a['motor_id'] for a in axes}) != 6 or len({a['feedback_id'] for a in axes}) != 6:
        raise ValueError('Duplicate CAN IDs')
    for a in axes:
        if not 1 <= a['motor_id'] <= 6 or not 1 <= a['feedback_id'] <= 2047:
            raise ValueError('Invalid CAN ID; motor 7 is excluded')
        for k in ('direction', 'ratio', 'offset', 'p_max', 'v_max', 't_max',
                  'lower', 'upper', 'effort_limit'):
            if not math.isfinite(a[k]): raise ValueError('Nonfinite axis parameter')
        if (a['direction'] not in (-1, 1) or min(a[k] for k in
                ('ratio', 'p_max', 'v_max', 't_max', 'effort_limit')) <= 0 or
                a['lower'] >= a['upper'] or a['effort_limit'] > a['ratio'] * a['t_max']):
            raise ValueError('Invalid calibration, range or torque bound')
    c = cfg['controller']
    if mode=='cli' and (any(c['kp']) or cfg.get('gripper_hold',{}).get('kp',0)!=0):
        raise ValueError('CLI mode requires normal arm/gripper KP=0')
    for key in ('kp', 'kd', 'gravity_gains'):
        if len(c[key]) != 6 or any(not math.isfinite(v) or v < 0 for v in c[key]):
            raise ValueError('Six nonnegative finite gains required')
    for i, a in enumerate(axes):
        if c['kp'][i]/a['ratio']**2 > 500 or c['kd'][i]/a['ratio']**2 > 5:
            raise ValueError('Motor PD gain out of MIT range')
    if not 0 < cfg['feedback_timeout'] <= .2 or not 0 < c['ramp_seconds'] <= 30:
        raise ValueError('Invalid timeout/ramp')
    return cfg


def command(axis, q, dq, target, gravity, kp, kd, gain, ramp):
    if not all(math.isfinite(v) for v in (q, dq, target, gravity, kp, kd, gain, ramp)):
        raise ValueError('Nonfinite control input')
    if not axis['lower'] <= q <= axis['upper']:
        raise ValueError('Joint position outside configured bounds')
    r, d = axis['ratio'], axis['direction']
    ramp = max(0., min(1., ramp))
    ff = max(-axis['effort_limit'], min(axis['effort_limit'], ramp * gain * gravity))
    p, v = ramp * kp, ramp * kd
    total = ff + p * (target-q) - v*dq
    if abs(total) > axis['effort_limit']:
        raise ValueError('Estimated joint PD+FF exceeds effort limit')
    return dict(position=d*r*(target-axis['offset']), velocity=0.,
                kp=p/r**2, kd=v/r**2, tau=d*ff/r)
