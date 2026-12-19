"""Observe gravity estimates only; deliberately no hardware or control client."""
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .model import GravityModel, compute_outputs


def extract(message, now_ns, timeout):
    names = list(message.name)
    if len(names) != len(set(names)) or len(message.position) != len(names):
        raise ValueError('Duplicate names or inconsistent position length')
    stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
    if stamp <= 0 or not 0 <= (now_ns - stamp) / 1e9 <= timeout:
        raise ValueError('Old, zero, or future sample stamp')
    q = [message.position[names.index(f'J{i}')] for i in range(6)]
    if not all(math.isfinite(v) for v in q):
        raise ValueError('Nonfinite joint position')
    return q, stamp


class Observer(Node):
    def __init__(self):
        super().__init__('gravity_observer')
        param = lambda key, default: self.declare_parameter(key, default).value
        model = param('model_path', '') or str(Path(get_package_share_directory(
            'follower_description')) / 'urdf/follower.urdf')
        if Path(model).name == 'follower_visual_j6.urdf':
            raise ValueError('Temporary J6 visualization is forbidden for dynamics')
        self.timeout = float(param('feedback_timeout', .5))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('Invalid feedback timeout')
        self.gains = list(param('gravity_gains', [1.] * 6))
        self.limits = list(param('joint_torque_limits', [3.5, 40., 12., 12., 12., 10.]))
        self.gripper = float(param('gripper_position', 0.))
        self.model = GravityModel(model, gravity=param('gravity_vector', [0., 0., -9.81]),
                                  gripper_position=self.gripper)
        self.directions = list(param('directions', [1.] * 6))
        self.ratios = list(param('ratios', [1.] * 6))
        compute_outputs(self.model, [0.] * 6, self.gains, self.limits,
                        self.directions, self.ratios)
        self.joint_pub = self.create_publisher(JointState, '/follower_gravity/joint_torque', 10)
        self.motor_pub = self.create_publisher(JointState, '/follower_gravity/motor_torque', 10)
        self.status_pub = self.create_publisher(String, '/follower_gravity/status', 10)
        self.latest = None
        self.last_stamp = 0
        self.last_receive = 0.
        self.create_subscription(JointState, param('input_topic', '/follower_display/joint_states'),
                                 self.receive, 10)
        self.create_timer(.1, self.watchdog)

    def status(self, valid, reason, **extra):
        data = dict(valid=valid, reason=reason, scope='estimate_only_no_motor_output',
                    modeled_axes=['J' + str(i) for i in range(6)],
                    unmodeled_motor_id=7, gripper_position=self.gripper,
                    installation_and_inertial_data_verified=False, **extra)
        self.status_pub.publish(String(data=json.dumps(data, allow_nan=False)))

    def receive(self, message):
        try:
            q, stamp = extract(message, self.get_clock().now().nanoseconds, self.timeout)
            if stamp <= self.last_stamp:
                raise ValueError('Nonincreasing source stamp')
            outputs = compute_outputs(self.model, q, self.gains, self.limits,
                                      self.directions, self.ratios)
            self.last_stamp = stamp
            self.last_receive = time.monotonic()
            self.latest = message
            for pub, names, values in (
                (self.joint_pub, [f'J{i}' for i in range(6)], outputs['joint']),
                (self.motor_pub, [f'motor_{i+1}' for i in range(6)], outputs['motor'])):
                msg = JointState()
                msg.header = message.header
                msg.name = names
                msg.effort = list(values)
                pub.publish(msg)
            self.status(True, '', raw_joint=list(outputs['raw_joint']),
                        saturated=list(outputs['saturated']),
                        feedback_age=(self.get_clock().now().nanoseconds - stamp) / 1e9)
        except (ValueError, KeyError, IndexError) as exc:
            self.latest = None
            self.status(False, str(exc))

    def watchdog(self):
        if self.latest is None:
            self.status(False, 'No valid feedback')
        elif (time.monotonic() - self.last_receive > self.timeout or
              not 0 <= (self.get_clock().now().nanoseconds - self.last_stamp) / 1e9 <= self.timeout):
            self.latest = None
            self.status(False, 'Feedback stale; no torque publication')


def main():
    rclpy.init()
    node = None
    try:
        node = Observer()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
