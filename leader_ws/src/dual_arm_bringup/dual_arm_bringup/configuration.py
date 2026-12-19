"""Composition seam: validated configuration -> URDF + controller parameters.

Pure functions; no device discovery, file writes, ROS initialization or motor I/O.
"""
import copy
import math
import xml.etree.ElementTree as ET

NAMES = [f'j{i}_joint' for i in range(7)]


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError(f'{label} must be finite numeric')
    return float(value)


def validate(cfg, real=False):
    cfg = copy.deepcopy(cfg)
    if cfg.get('transport') not in ('mock', 'damiao', 'socketcan'):
        raise ValueError('unknown transport')
    reference = cfg.setdefault('reference_runtime', False)
    if type(reference) is not bool:
        raise ValueError('reference_runtime must be boolean')
    if reference and cfg['transport'] not in ('mock', 'socketcan'):
        raise ValueError('reference_runtime requires SocketCAN (or offline mock)')
    if 'reference_runtime' in cfg.get('controller', {}):
        raise ValueError('reference_runtime belongs at profile top level, not controller')
    joints = cfg.get('joints', [])
    if [j.get('name') for j in joints] != NAMES:
        raise ValueError('exactly seven ordered joints j0_joint..j6_joint required')
    for key in ('motor_id', 'feedback_id'):
        ids = [j[key] for j in joints]
        if len(set(ids)) != 7 or any(type(i) is not int for i in ids):
            raise ValueError(f'duplicate or noninteger {key}')
    if set(j['motor_id'] for j in joints) & set(j['feedback_id'] for j in joints):
        raise ValueError('motor and feedback CAN IDs must not overlap')
    for j in joints:
        for k in ('p_max', 'v_max', 't_max', 'scale', 'effort_limit'):
            if number(j[k], k) <= 0:
                raise ValueError(f'{k} must be positive')
        if number(j['direction'], 'direction') not in (-1.0, 1.0):
            raise ValueError('direction must be +/-1')
        number(j['offset'], 'offset')
        if number(j['lower'], 'lower') >= number(j['upper'], 'upper'):
            raise ValueError('require hard lower < hard upper')
        if 'soft_lower' in j or 'soft_upper' in j:
            raise ValueError('soft limits removed; use verified hard lower/upper only')
        if j['effort_limit'] > j['t_max'] / j['scale']:
            raise ValueError('joint effort limit exceeds motor-side range')
        if not 1 <= j['motor_id'] <= 15 or not 1 <= j['feedback_id'] <= 2047:
            raise ValueError('CAN addressing out of range')
    for removed in ('damping', 'hold_kp', 'hold_kd', 'soft_limit_gain'):
        if removed in cfg['controller']:
            raise ValueError(f'{removed} removed; use MIT kp/kd without mode switching')
    for key in ('gravity_gains', 'kp', 'kd'):
        a = cfg['controller'][key]
        if len(a) != 7 or any(number(x, key) < 0 for x in a):
            raise ValueError(f'{key} must contain seven nonnegative values')
    for key in ('gravity_gains_negative', 'gravity_phase'):
        if key in cfg['controller']:
            a = cfg['controller'][key]
            if key == 'gravity_gains_negative' and len(a) == 0:
                continue
            if len(a) != 7 or any(not math.isfinite(number(x, key)) for x in a):
                raise ValueError(f'{key} must contain seven finite values')
            if key == 'gravity_gains_negative' and any(x < 0 for x in a):
                raise ValueError('negative gravity gains must be nonnegative')
    for i, j in enumerate(joints):
        if cfg['controller']['kp'][i] * j['scale']**2 > 500 or cfg['controller']['kd'][i] * j['scale']**2 > 5:
            raise ValueError('joint kp/kd exceed motor-side MIT limits after scale squared conversion')
    for key in ('ramp_seconds',):
        if number(cfg['controller'][key], key) < 0:
            raise ValueError(f'{key} must be nonnegative')
    if not 0 < number(cfg['feedback_timeout'], 'feedback_timeout') <= 0.2:
        raise ValueError('feedback_timeout must be in (0, 0.2]')
    if real:
        # Operator checklist metadata is informational, not an activation gate.
        if cfg['transport'] == 'mock':
            raise ValueError('real launch requires a real transport')
        if not cfg.get('device'):
            raise ValueError('real launch requires an explicit device')
    elif cfg['transport'] != 'mock':
        raise ValueError('mock launch refuses a real transport')
    return cfg


def compose(model_xml, cfg, model_path, real=False, *, with_follower=True, enable_home=False):
    cfg = validate(cfg, real)
    if enable_home:
        if not real or with_follower or cfg['reference_runtime']:
            raise ValueError('Real home requires standalone leader with strict runtime')
        checks = cfg.get('commissioning', {})
        required = ('motor_ranges_verified', 'calibration_verified', 'mechanical_limits_verified',
                    'motor_timeout_verified', 'support_and_power_cut_ready')
        missing = [key for key in required if checks.get(key) is not True]
        if missing:
            raise ValueError('Real home requires verified commissioning: ' + ', '.join(missing))
    root = ET.fromstring(model_xml)
    if root.find('ros2_control') is not None:
        raise ValueError('model must not already embed hardware')
    actual = [j.attrib['name'] for j in root.findall('joint') if j.attrib['type'] != 'fixed']
    if actual != NAMES:
        raise ValueError('model/config joint ordering mismatch')
    control = ET.SubElement(root, 'ros2_control', name='LeaderSystem', type='system')
    hw = ET.SubElement(control, 'hardware')
    ET.SubElement(hw, 'plugin').text = 'dual_arm_hardware/LeaderSystem'
    for key in ('transport', 'device', 'bitrate', 'commissioned', 'feedback_timeout', 'reference_runtime'):
        v = cfg[key]
        ET.SubElement(hw, 'param', name=key).text = str(v).lower() if isinstance(v, bool) else str(v)
    for j in cfg['joints']:
        item = ET.SubElement(control, 'joint', name=j['name'])
        for key, v in j.items():
            if key not in ('name', 'soft_lower', 'soft_upper'):
                ET.SubElement(item, 'param', name=key).text = str(v)
        for key in ('position', 'velocity', 'kp', 'kd', 'effort'):
            ET.SubElement(item, 'command_interface', name=key)
        for key in ('position', 'velocity', 'effort', 'valid', 'feedback_age', 'error_code', 'temperature'):
            ET.SubElement(item, 'state_interface', name=key)
    params = dict(cfg['controller'])
    params.update(joints=NAMES, model_path=str(model_path),
                  effort_limits=[float(j['effort_limit']) for j in cfg['joints']],
                  home_enabled=enable_home or (not real and not cfg['reference_runtime']),
                  home_lower=[float(j['lower']) for j in cfg['joints']],
                  home_upper=[float(j['upper']) for j in cfg['joints']],
                  feedback_timeout=float(cfg['feedback_timeout']),
                  reference_runtime=cfg['reference_runtime'], status_topic='/leader/status', joint_states_topic='/leader/joint_states')
    manager = {'update_rate': 200,
               'gravity_controller.type': 'dual_arm_controllers/GravityController',
               'joint_state_broadcaster.type': 'joint_state_broadcaster/JointStateBroadcaster'}
    return ET.tostring(root, encoding='unicode'), manager, params
