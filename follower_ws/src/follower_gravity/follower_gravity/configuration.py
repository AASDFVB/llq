"""Plain follower profile -> ROS parameters/readback mapping, without device I/O."""
import math


def compose(cfg):
    if cfg.get('transport') != 'socketcan_readonly':
        raise ValueError('Only read-only transport supported')
    joints = cfg['joints']
    if [j['name'] for j in joints] != [f'J{i}' for i in range(7)]:
        raise ValueError('Exactly seven ordered J0..J6 mappings required')
    for j in joints:
        for key in ('direction', 'ratio', 'offset'):
            if not math.isfinite(j[key]):
                raise ValueError('Nonfinite mapping')
        if j['direction'] not in (-1, 1) or j['ratio'] <= 0:
            raise ValueError('Invalid direction/ratio')
    if joints[6].get('modeled') is not False:
        raise ValueError('Uncalibrated gripper motor cannot be modeled')
    return dict(input_topic=cfg['input_topic'], feedback_timeout=cfg['feedback_timeout'],
                gravity_vector=cfg['gravity_vector'], gripper_position=cfg['gripper_position'],
                gravity_gains=cfg['controller']['gravity_gains'],
                joint_torque_limits=[j['effort_limit'] for j in joints[:6]],
                directions=[j['direction'] for j in joints[:6]],
                ratios=[j['ratio'] for j in joints[:6]])
