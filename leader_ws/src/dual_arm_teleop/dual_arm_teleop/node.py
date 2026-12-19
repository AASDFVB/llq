"""ROS adapter. Policy lives in MirrorCore; importing core/link needs no ROS."""
import json
import math
import time
from dataclasses import replace

from .core import LeaderSample, MirrorCore, MirrorMapper
from .link import MockFollowerLink, SerialFollowerLink
from .protocol import CMD_ENABLE, CMD_DISABLE, CMD_ESTOP, CMD_RESET_STOP


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class SampleMatcher:
    """Exact source stamp + joint-name match, bounded storage, oldest receipt age.

    A newer unmatched message does NOT refresh an older matched sample's age.
    """
    def __init__(self, joint_names, clock, limit=32):
        self.names, self.clock, self.limit = tuple(joint_names), clock, limit
        if len(self.names) != 7 or len(set(self.names)) != 7:
            raise ValueError('joint_names must contain seven unique names')
        self.positions, self.statuses = {}, {}

    def push(self, kind, message):
        stamp = stamp_ns(message.header)
        own, other = (self.positions, self.statuses) if kind == 'position' else (self.statuses, self.positions)
        own[stamp] = (message, self.clock())
        while len(own) > self.limit:
            del own[next(iter(own))]
        if stamp not in other:
            return None
        pos, pt = self.positions.pop(stamp)
        status, st = self.statuses.pop(stamp)
        def reorder(names, values):
            if len(names) != 7 or len(set(names)) != 7 or set(names) != set(self.names) or len(values) != 7:
                raise ValueError('joint names/fields must contain exactly the configured seven joints')
            return tuple(values[list(names).index(name)] for name in self.names)
        return LeaderSample(
            reorder(pos.name, pos.position), reorder(status.joint_names, status.valid),
            reorder(status.joint_names, status.feedback_age), reorder(status.joint_names, status.error_code),
            stamp, stamp, min(pt, st), str(status.mode), bool(status.fault),
            reorder(status.joint_names, status.temperature))


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rcl_interfaces.msg import ParameterDescriptor
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    from dual_arm_interfaces.msg import LeaderStatus

    class MirrorNode(Node):
        def __init__(self):
            super().__init__('mirror_node')
            def param(name, default):
                if name == 'hold_joints':
                    # ROS otherwise infers [] as BYTE_ARRAY, rejecting an empty
                    # all-axis profile against the INTEGER_ARRAY default.
                    value = self.declare_parameter(name, default,
                        descriptor=ParameterDescriptor(dynamic_typing=True)).value
                    return [] if value is None else value
                return self.declare_parameter(name, default).value
            names = param('joint_names', ['joint' + str(i + 1) for i in range(7)])
            self.follower_names = param('follower_joint_names', names)
            if len(self.follower_names) != 7 or len(set(self.follower_names)) != 7:
                raise ValueError('follower_joint_names must contain seven unique names')
            mapper = MirrorMapper(tuple(param('mirror_sign', [1.] * 7)), tuple(param('mirror_offset', [0.] * 7)))
            options = {}
            for key, default in (
                ('leader_limit_lo', [-6.28, -4.712, -6.28, -6.28, -6.28, -6.28, -6.28]),
                ('leader_limit_hi', [6.28, 0., 6.28, 6.28, 6.28, 6.28, 6.28]),
                ('follower_limit_lo', [-6.3] * 7), ('follower_limit_hi', [6.3] * 7)):
                options[key.replace('_limit_', '_')] = tuple(param(key, default))
            for key, default in (('hold_joints', [4, 6]), ('leader_timeout', .2),
                                 ('follower_timeout', .2), ('max_velocity', .25),
                                 ('max_step', .005), ('align_tolerance', .03), ('align_timeout', 30.),
                                 ('home_max_velocity', .2), ('home_settle_tolerance', .05),
                                 ('home_settle_timeout', 3.0)):
                options[key] = param(key, default)
            self.core = MirrorCore(clock=time.monotonic, mapper=mapper, **options)
            self.matcher = SampleMatcher(names, time.monotonic)
            mock = param('mock', True)
            port, baud = param('follower_port', ''), param('follower_baud', 115200)
            follower_transport = param('follower_transport', 'usb_cdc')
            status_hz = param('follower_status_hz', 20.)
            target_hz = param('follower_target_hz', 50.)
            if not math.isfinite(target_hz) or not 0 < target_hz <= 50:
                raise ValueError('follower_target_hz must be in (0, 50]')
            self.target_period = 1. / target_hz
            self.last_target = float('-inf')
            self.link = (MockFollowerLink(clock=time.monotonic) if mock else
                         SerialFollowerLink(clock=time.monotonic, port=port, baud=baud,
                                            follower_transport=follower_transport, status_hz=status_hz))
            self.last_raw_status = None
            self.reset_transaction = None
            self.reset_ack = False
            self.reset_requested = 0.
            self.estop_sent = False
            self.js_pub = self.create_publisher(JointState, '/follower/joint_states', 10)
            self.state_pub = self.create_publisher(String, '/teleop/state', 10)
            self.create_subscription(JointState, '/leader/joint_states', lambda msg: self.leader('position', msg), qos_profile_sensor_data)
            self.create_subscription(LeaderStatus, '/leader/status', lambda msg: self.leader('status', msg), qos_profile_sensor_data)
            self.create_service(SetBool, '~/follow', self.follow)
            self.create_service(SetBool, '~/enable', self.enable)
            self.create_service(Trigger, '~/reset', self.reset)
            self.create_service(Trigger, '~/home', self.home)
            self.create_service(Trigger, '~/estop', self.estop)
            self.timer = self.create_timer(.02, self.tick)

        def fail(self, reason):
            self.core.stop(reason)
            if not self.estop_sent:
                self.estop_sent = True
                try:
                    self.link.command(CMD_ESTOP)
                except Exception as exc:
                    self.get_logger().error('ESTOP best effort failed: ' + str(exc))

        def leader(self, kind, message):
            try:
                # Fault/mode failures are acted on even before the matching position arrives.
                if kind == 'status' and (message.fault or message.mode != 'gravity'
                                          or len(message.valid) != 7 or not all(message.valid)
                                          or len(message.error_code) != 7
                                          or any(code not in (0, 1) for code in message.error_code)):
                    self.fail('leader_status_unhealthy')
                    return
                sample = self.matcher.push(kind, message)
                if sample is not None and not self.core.accept_leader(sample):
                    self.fail(self.core.reason)
            except Exception as exc:
                self.fail('leader_input: ' + str(exc))

        def follow(self, request, response):
            if request.data:
                response.success = self.core.follow(True)
            else:
                self.fail('operator_follow_stop_freeze')
                response.success = True
            response.message = self.core.state if response.success else 'fresh healthy leader/status and enabled follower required; reset latch first'
            return response

        def enable(self, request, response):
            try:
                if request.data and (self.core.state == self.core.STOPPED or not self.core.healthy()):
                    response.success, response.message = False, 'fresh healthy leader and follower required; reset latch first'
                else:
                    self.core.follow(False)
                    self.link.command(CMD_ENABLE if request.data else CMD_DISABLE, b'\x7f')
                    response.success, response.message = True, 'control submitted; ACK/STATUS monitored, no auto-follow'
            except Exception as exc:
                self.fail('enable: ' + str(exc))
                response.success, response.message = False, str(exc)
            return response

        def home(self, request, response):
            try:
                if self.core.state == self.core.HOMING:
                    response.success, response.message = True, 'home already active'
                elif self.core.state == self.core.STOPPED or not self.core.healthy():
                    response.success, response.message = False, 'fresh healthy leader/follower and enabled follower required'
                elif self.core.follower is None or self.core.follower.state not in (1, 2):
                    response.success, response.message = False, 'follower must be enabled'
                elif self.core.home():
                    response.success, response.message = True, (
                        'home started: joint-space minimum-jerk to follower zero; '
                        'no obstacle avoidance; use ESTOP to abort')
                else:
                    response.success, response.message = False, 'home rejected'
            except Exception as exc:
                self.fail('home: ' + str(exc))
                response.success, response.message = False, str(exc)
            return response

        def reset(self, request, response):
            if self.core.state == self.core.HOMING:
                response.success, response.message = False, 'home in progress; wait or ESTOP first'
                return response
            now, raw = time.monotonic(), self.last_raw_status
            # A stopped STATUS may be used only to request RESET_STOP, never as
            # a healthy sample. Local reset waits for ACK AND a new healthy STATUS.
            candidate = replace(raw, state=0, stop_reason=0) if raw is not None else None
            recoverable = raw is not None and raw.state in (0, 1, 2, 3) and raw.stop_reason in (0, 1, 2, 3, 4)
            if (self.reset_transaction is not None or not recoverable or
                    not self.core._leader_ok(self.core.leader, now) or
                    not self.core._follower_ok(candidate, now)):
                response.success, response.message = False, 'fresh valid leader and recoverable follower STATUS required'
                return response
            try:
                self.reset_transaction = self.link.command(CMD_RESET_STOP)
                self.reset_ack = False
                self.reset_requested = now
                response.success, response.message = True, 'reset submitted; waiting ACK + new healthy STATUS; no auto-follow'
            except Exception as exc:
                self.fail('reset: ' + str(exc))
                response.success, response.message = False, str(exc)
            return response

        def estop(self, request, response):
            self.fail('operator_estop')
            response.success, response.message = True, 'STOPPED latched; ESTOP best effort sent'
            return response

        def tick(self):
            try:
                samples = self.link.poll()
                while self.link.completed:
                    key = self.link.completed.popleft()
                    if key == self.reset_transaction:
                        self.reset_ack = True
                for sample in samples:
                    self.last_raw_status = sample
                    msg = JointState()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.name, msg.position, msg.velocity = self.follower_names, list(sample.position), list(sample.velocity)
                    self.js_pub.publish(msg)
                    if not self.core.accept_follower(sample):
                        self.fail(self.core.reason)
                if self.reset_transaction is not None:
                    if self.reset_ack and self.core.follower is not None and self.core.follower.received_at > self.reset_requested and self.core.reset():
                        self.reset_transaction, self.reset_ack, self.estop_sent = None, False, False
                    elif time.monotonic() - self.reset_requested >= .5:
                        self.reset_transaction = None
                        self.fail('reset healthy STATUS timeout')
                # An enabled HOLD arm must not keep old angles if either input
                # stream vanishes, even before the operator requests follow.
                if (self.reset_transaction is None and self.last_raw_status is not None
                        and self.last_raw_status.state in (1, 2) and not self.core.healthy()):
                    self.fail('enabled_without_fresh_feedback')
                # Compute only at the transmitted target cadence: computing at
                # 50Hz then dropping frames would accumulate >max_step on wire.
                now = time.monotonic()
                target = None
                target_slot_ready = (self.link.target_ready() if isinstance(self.link, SerialFollowerLink)
                                     else True)
                if now - self.last_target >= self.target_period - 1e-9 and target_slot_ready:
                    target = self.core.step()
                    if target is not None:
                        self.last_target = now
                if self.core.state == self.core.STOPPED:
                    self.fail(self.core.reason)
                if target is not None:
                    self.link.set_target(target)
            except Exception as exc:
                self.reset_transaction = None
                self.fail('follower_link: ' + str(exc))
            diagnostic = self.core.snapshot()
            raw = self.last_raw_status
            diagnostic['follower_raw'] = (None if raw is None else {
                'state': raw.state, 'stop_reason': raw.stop_reason, 'flags': raw.flags,
                'received_at': raw.received_at, 'age': time.monotonic() - raw.received_at,
                'position': list(raw.position),
            })
            self.state_pub.publish(String(data=json.dumps(diagnostic, allow_nan=False)))

        def cleanup(self):
            self.timer.cancel()
            self.fail('shutdown_freeze')
            self.link.close()

    rclpy.init(args=args)
    node = None
    try:
        node = MirrorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.cleanup()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
