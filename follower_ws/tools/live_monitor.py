#!/usr/bin/env python3
"""Read-only follower target/feedback monitor; never sends control commands."""
import argparse
import json
import time
from pathlib import Path

import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--hz', type=float, default=20.0)
    parser.add_argument('--log', default='/tmp/follower_live_monitor.jsonl')
    parser.add_argument('--print-every', type=float, default=0.25)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('follower_readonly_monitor')
    state = {'joints': None, 'velocities': {}, 'efforts': {}, 'joints_at': 0.0, 'status': None, 'status_at': 0.0}

    def joints(msg):
        values = dict(zip(msg.name, msg.position))
        state['joints'] = values
        state['velocities'] = dict(zip(msg.name, msg.velocity))
        state['efforts'] = dict(zip(msg.name, msg.effort))
        state['joints_at'] = time.monotonic()

    def status(msg):
        try:
            values = json.loads(msg.data)
        except Exception:
            return
        state['status'] = values
        state['status_at'] = time.monotonic()

    node.create_subscription(JointState, '/follower/joint_states', joints, 10)
    node.create_subscription(String, '/follower_gravity/control_status', status, 10)
    out = Path(args.log)
    period = 1.0 / max(args.hz, 1.0)
    last_sample = last_print = 0.0
    print(f'LOG {out}', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            if now - last_sample < period:
                continue
            last_sample = now
            s = state['status'] or {}
            q = state['joints'] or {}
            names = [f'J{i}' for i in range(6)]
            target = s.get('arm_hold_targets')
            if isinstance(target, list) and len(target) == 6 and all(isinstance(x, (int, float)) for x in target):
                error = {name: round(target[i] - q[name], 6) if name in q else None
                         for i, name in enumerate(names)}
            else:
                target, error = None, None
            rec = {
                'time': round(now, 4),
                'active': s.get('active'),
                'fault': s.get('fault'),
                'feedback_valid': s.get('feedback_valid'),
                'operation_mode': s.get('operation_mode'),
                'jog_axis': s.get('jog_axis'),
                'jog_state': s.get('jog_state'),
                'jog_reason': s.get('jog_reason'),
                'path_state': s.get('path_state'),
                'path_plan_id': s.get('path_plan_id'),
                'path_reason': s.get('path_reason'),
                'home_state': s.get('home_state'),
                'target': target,
                'actual': {name: q.get(name) for name in names + ['J6L']},
                'velocity': {name: state['velocities'].get(name) for name in names + ['J6L']},
                'effort': {name: state['efforts'].get(name) for name in names + ['J6L']},
                'error': error,
                'gripper_target_pm': s.get('gripper_hold_target_pm'),
                'joints_age_ms': round((now - state['joints_at']) * 1000, 1) if state['joints_at'] else None,
            }
            with out.open('a') as fh:
                fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
            if now - last_print >= args.print_every:
                last_print = now
                print(json.dumps(rec, ensure_ascii=False), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
