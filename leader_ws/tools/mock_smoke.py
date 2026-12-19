#!/usr/bin/env python3
"""Launch ONLY the installed mock profile in an isolated DDS domain; exercise real ROS seams.

No project legacy script is imported. Never accepts a real profile or device argument.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    root = Path(__file__).resolve().parents[1]
    os.environ['ROS_DOMAIN_ID'] = '87'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    # Inherit the sourced environment but avoid the deprecated setting.
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    report_dir = root/'reports'; report_dir.mkdir(exist_ok=True)
    import rclpy
    from rclpy.node import Node
    from dual_arm_interfaces.msg import LeaderStatus
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument('--wireless-profile', action='store_true',
                          help='Test wireless timing and seven-axis mapping with mock transport only')
    profiles.add_argument('--usb-profile', action='store_true',
                          help='Test native USB profile with mock transport only')
    args = parser.parse_args()
    report_prefix = 'mock_usb' if args.usb_profile else ('mock_wireless' if args.wireless_profile else 'mock')
    launch_args = ['ros2', 'launch', 'dual_arm_bringup', 'mock.launch.py', 'rviz:=false']
    if args.wireless_profile:
        launch_args.append('mirror_profile:=' + str(root/'src/dual_arm_bringup/config/mirror.wireless.yaml'))
    if args.usb_profile:
        launch_args.append('mirror_profile:=' + str(root/'src/dual_arm_bringup/config/mirror.usb.yaml'))
    log = (report_dir/(report_prefix + '_launch.log')).open('w')
    proc = subprocess.Popen(launch_args,
                            cwd=root, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = Node('llq_mock_acceptance')
    latest = {}; counts = {'status': 0, 'joint': 0, 'follower': 0, 'tf': 0}
    from tf2_msgs.msg import TFMessage
    def record(key, msg):
        latest[key] = msg
        if key in counts: counts[key] += 1
    node.create_subscription(LeaderStatus, '/leader/status', lambda m: record('status', m), 20)
    node.create_subscription(JointState, '/leader/joint_states', lambda m: record('joint', m), 20)
    node.create_subscription(JointState, '/follower/joint_states', lambda m: record('follower', m), 20)
    node.create_subscription(String, '/teleop/state', lambda m: record('teleop', json.loads(m.data)), 20)
    node.create_subscription(TFMessage, '/tf', lambda m: record('tf', m), 20)
    def until(predicate, timeout=10.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if proc.poll() is not None: raise RuntimeError('mock launch exited early')
            rclpy.spin_once(node, timeout_sec=.02)
            if predicate(): return
        raise AssertionError('timed out: ' + str(latest.get('teleop', {})))
    def service(name, typ, req):
        client = node.create_client(typ, name)
        if not client.wait_for_service(timeout_sec=5): raise AssertionError('missing ' + name)
        future = client.call_async(req)
        until(future.done, 5.)
        result = future.result()
        node.destroy_client(client)
        if not result.success: raise AssertionError(name + ': ' + result.message)
        return result.message
    results = {}
    try:
        until(lambda: counts['status'] >= 20 and counts['joint'] >= 20 and counts['tf'] > 0 and
              latest.get('teleop', {}).get('healthy', False))
        status = latest['status']
        assert not status.fault and all(status.valid) and len(status.joint_names) == 7
        assert all(e == 1 for e in status.error_code), list(status.error_code)
        assert all(math.isfinite(a) and 0 <= a < .2 for a in status.feedback_age)
        results['initial_healthy'] = True
        results['enable'] = service('/mirror_node/enable', SetBool, SetBool.Request(data=True))
        # Command service success means submitted, not that the next STATUS arrived.
        # Require several fresh follower/teleop cycles before follow.
        before_enable = counts['follower']
        until(lambda: counts['follower'] >= before_enable + 3 and
              latest.get('teleop', {}).get('healthy', False))
        results['follow'] = service('/mirror_node/follow', SetBool, SetBool.Request(data=True))
        until(lambda: latest.get('teleop', {}).get('state') == 'FOLLOWING')
        assert latest['status'].mode == 'gravity'
        assert not any(name == '/gravity_controller/hold' for name, _ in node.get_service_names_and_types())
        results['single_gravity_mode_no_hold_service'] = True
        results['freeze'] = service('/mirror_node/estop', Trigger, Trigger.Request())
        until(lambda: latest.get('teleop', {}).get('state') == 'STOPPED')
        results['reset'] = service('/mirror_node/reset', Trigger, Trigger.Request())
        until(lambda: latest.get('teleop', {}).get('state') == 'IDLE')
        results['no_auto_follow_after_reset'] = True
        start_count, start = counts['status'], time.monotonic()
        until(lambda: time.monotonic() - start >= 1.0)
        results['observed_status_hz'] = (counts['status'] - start_count) / (time.monotonic() - start)
        assert 150.0 <= results['observed_status_hz'] <= 250.0, results['observed_status_hz']
        results['scope'] = 'static DDS lifecycle/validity smoke, not dynamic plant accuracy'
        results['counts'] = counts
        results['tracking'] = latest['teleop']
        results['passed'] = True
    except Exception as exc:
        results.update(passed=False, error=str(exc), counts=counts)
        raise
    finally:
        if proc.poll() is None:
            # Signal launch only; it forwards termination once, avoiding double SIGINT.
            proc.send_signal(signal.SIGINT)
            try: proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try: proc.wait(timeout=5)
                except subprocess.TimeoutExpired: os.killpg(proc.pid, signal.SIGKILL); proc.wait()
        log.close()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        (report_dir/(report_prefix + '_acceptance.json')).write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
