#!/usr/bin/env python3
"""Exclusive follower serial gravity follow (ROS leader, six arm axes only)."""
import argparse
import math
import queue
import struct
import threading
import time
from dataclasses import dataclass

from gravity_console import CommandRejected, Link

JOINT_NAMES = tuple(f'j{i}_joint' for i in range(6))
# The host sends ROS joint targets for J0..J5 unchanged; the C board applies the
# J0 physical mirror sign in firmware (app/reference_follow_sign.h).
# Reference firmware drops position teleop after 300 ms without a target.
MAX_AGE = .3
PERIOD = .02
STATUS_PERIOD = 1.0
STATUS_GRACE = 2.5
TARGET_EPS = 1e-4
KEEPALIVE = .1


class SafetyError(ValueError):
    pass


# Follow targets are accepted within +-2*pi. The C board no longer enforces the
# per-axis ROS range on 0x14 (it still rejects anything beyond +-2*pi) and the
# reference board has no soft limit, so the envelope must be kept clear.
FOLLOW_LIMIT = 2 * math.pi


def stamp_ns(header):
    stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
    if stamp <= 0 or not 0 <= header.stamp.nanosec < 1_000_000_000:
        raise SafetyError('invalid source stamp')
    return stamp


def six_values(names, values):
    # Actual ROS publisher contains J0..J6; permit the six-axis subset but
    # reject duplicate/unknown names or incomplete field arrays.
    if (len(names) != len(values) or len(names) != len(set(names)) or
            set(names) not in (set(JOINT_NAMES), set(JOINT_NAMES) | {'j6_joint'})):
        raise SafetyError('invalid leader joint names/fields')
    return tuple(values[list(names).index(name)] for name in JOINT_NAMES)


def finite(values):
    if not all(math.isfinite(x) for x in values):
        raise SafetyError('nonfinite joint data')
    return values


@dataclass(frozen=True)
class Sample:
    stamp: int
    received: float
    target: tuple
    feedback_age: tuple
    velocity: tuple


class LeaderInput:
    """Match exact source stamps; health faults latch until process restart.

    ROS source clock and monotonic receipt clock are independent checks. A
    replayed or unmatched message cannot refresh a previously matched pair.
    All accesses from the ROS and serial threads use the same lock.
    """
    def __init__(self, ros_now_ns, clock=time.monotonic):
        self.ros_now_ns = ros_now_ns
        self.clock = clock
        self.lock = threading.Lock()
        self.pending = {'position': {}, 'status': {}}
        self.latest_stamp = {'position': 0, 'status': 0}
        self.sample = None
        self.failure = None

    def fail(self, reason):
        with self.lock:
            self.failure = self.failure or str(reason)

    def _check_age(self, stamp, received, feedback_age):
        source_age = (self.ros_now_ns() - stamp) / 1e9
        arrival_age = self.clock() - received
        if (not 0 <= source_age <= MAX_AGE or not 0 <= arrival_age <= MAX_AGE or
                any(not 0 <= a <= MAX_AGE - max(source_age, arrival_age) for a in feedback_age)):
            raise SafetyError('stale/future leader feedback')

    def push(self, kind, msg):
        with self.lock:
            if self.failure:
                return
            try:
                received, stamp = self.clock(), stamp_ns(msg.header)
                if stamp <= self.latest_stamp[kind]:
                    raise SafetyError('duplicate/out-of-order leader sample')
                if kind == 'position':
                    names = frozenset(msg.name)
                    values = finite(six_values(msg.name, msg.position))
                    velocity = finite(six_values(msg.name, msg.velocity))
                    # Convert before any transmission; overflow/nonfinite float32
                    # is an input failure, not something to silently clamp.
                    values = struct.unpack('<6f', struct.pack('<6f', *values))
                    finite(values)
                    self._check_age(stamp, received, ())
                    values = (values, velocity)
                else:
                    names = frozenset(msg.joint_names)
                    valid = six_values(msg.joint_names, msg.valid)
                    errors = six_values(msg.joint_names, msg.error_code)
                    values = finite(six_values(msg.joint_names, msg.feedback_age))
                    finite(six_values(msg.joint_names, msg.temperature))
                    if (msg.fault or msg.mode != 'gravity' or not all(valid) or
                            any(code not in (0, 1) for code in errors)):
                        raise SafetyError('unhealthy leader status')
                    self._check_age(stamp, received, values)
                self.latest_stamp[kind] = stamp
                own = self.pending[kind]
                own[stamp] = (values, received, names)
                if len(own) > 32:
                    del own[next(iter(own))]
                if all(stamp in pending for pending in self.pending.values()):
                    (q, velocity), pt, pn = self.pending['position'].pop(stamp)
                    ages, st, sn = self.pending['status'].pop(stamp)
                    if pn != sn:
                        raise SafetyError('joint names differ across stamped leader pair')
                    self._check_age(stamp, min(pt, st), ages)
                    self.sample = Sample(stamp, min(pt, st), q, ages, velocity)
            except Exception as exc:
                self.failure = str(exc)

    def sample_now(self):
        with self.lock:
            if self.failure:
                raise SafetyError(self.failure)
            if self.sample is None:
                return None
            s = self.sample
            self._check_age(s.stamp, s.received, s.feedback_age)
            return s

    def target(self):
        s = self.sample_now()
        return s.target if s else None

    def resume(self):
        """Clear a latched input failure after a pause; require a fresh ROS pair."""
        with self.lock:
            self.failure = None
            self.sample = None
            self.pending = {'position': {}, 'status': {}}


class FollowSession:
    """Reference-style serial follow; never enables motors remotely."""
    def __init__(self, link, leader, report=print, clock=time.monotonic,
                 stream=False, stream_hz=50, target_hz=0, poll=True, follow_slew=None):
        self.link, self.leader, self.report, self.clock = link, leader, report, clock
        self.stream = stream
        self.stream_hz = stream_hz
        self.target_hz = target_hz
        self.poll = poll
        self.follow_slew = follow_slew
        self.slew_sent = False
        self.stream_sent = False
        self.last_stream_count = 0
        self.last_stream_time = None
        self._stream_reason = None
        self._stream_reason_time = None
        self._stream_blocked = False
        self._poll_blocked = False
        self._paused_reported = False
        self.arm_attempted = False
        self.following = False
        self.closed = False
        self.last_tick = None
        self.last_status_check = None
        self.status_ok_time = None
        self.status_error_reported = False
        self.status_allowed = False
        self.last_sent_target = None
        self.last_target_time = None
        self.paused = False
        self.qmin = (-FOLLOW_LIMIT,) * 6
        self.qmax = (FOLLOW_LIMIT,) * 6

    def stop(self, reason):
        if self.closed:
            return
        self.closed = True  # latch BEFORE any final I/O, including stop itself
        self.following = False
        if self.stream_sent:
            try:
                self.link.write_only(0x19, payload=b'\x00\x00')
            except Exception:
                pass
            self.stream_sent = False
        if self.arm_attempted:
            try:
                self.link.write_only(0x15)
            except Exception as exc:
                self.report(f'停止命令发送失败: {exc}；等待固件目标看门狗。')
        self.report(f'已退出跟随/停止发送目标；{reason}。参考上电模式下本地空载补偿仍可能继续；'
                    '停机请可靠支撑并使用独立急停/切断动力。')

    def _state(self):
        state, = struct.unpack('<B', self.link.request(0x16, 0x8a))
        if state not in (0, 1, 2, 3):
            raise SafetyError('invalid follow state')
        return state

    ARM_SEEN = 0x3f  # J0..J5 must have fresh C-board feedback; J6 gripper is optional

    def _query_allowed(self):
        g = struct.unpack('<BBBff', self.link.request(0x0d, 0x86))
        h = struct.unpack('<BBB', self.link.request(0x10, 0x88))
        grip = struct.unpack('<BBB', self.link.request(0x12, 0x89))
        # 0x0e reports the calibrated flag and the per-axis fresh-feedback mask.
        # Without this the host keeps sending targets while the C board has lost
        # all motor feedback (state=idle is still an allowed follow state).
        pos = struct.unpack('<BB7f', self.link.request(0x0e, 0x87))
        state = self._state()
        if state not in (0, 2):
            raise SafetyError('reference firmware follow state must be idle or following')
        self.following = state == 2
        allowed = (g[0] == 1 and g[1] == 1 and g[2] in (0, 1) and
                   math.isfinite(g[4]) and 0 <= g[4] <= 1 and
                   math.isfinite(g[3]) and 0 <= g[3] <= 1 and
                   h[0] == 0 and h[2] == 0 and
                   pos[0] == 1 and (pos[1] & self.ARM_SEEN) == self.ARM_SEEN and
                   grip[0] in (0, 1, 2, 3) and grip[2] == 0)
        return allowed

    def _operator_command(self, command):
        cmd = payload = None
        if command == 'open-confirm':
            cmd, payload = 0x11, b'\x01'
        elif command == 'close-confirm':
            cmd, payload = 0x11, b'\x02'
        elif command.startswith('grip-confirm'):
            bits = command.split()
            if len(bits) == 2:
                try:
                    value = float(bits[1])
                except ValueError:
                    value = float('nan')
                if math.isfinite(value):
                    cmd, payload = 0x11, b'\x03' + struct.pack('<f', value)
        elif command == 'payload-on-confirm':
            cmd, payload = 0x0C, b'\x01'
        elif command == 'payload-off-confirm':
            cmd, payload = 0x0C, b'\x00'
        if cmd is None:
            self.report('支持 open-confirm / close-confirm / grip-confirm XOUT / '
                        'payload-on-confirm / payload-off-confirm / quit')
            return
        try:
            self.link.request(cmd, payload=payload)
            self.report(f'已发送夹爪/负载命令 {command}')
        except CommandRejected as exc:
            self.report(f'夹爪/负载命令被拒绝：{exc}')
        except TimeoutError:
            self.report(f'夹爪/负载命令 {command} 应答超时；可能已接收，先观察，不重复发送。')

    def tick(self, command=''):
        if self.closed:
            return
        if command == 'quit':
            self.stop('operator quit')
            return
        now = self.clock()
        if self.last_tick is not None and now - self.last_tick < PERIOD - 1e-9:
            return
        self.last_tick = now
        try:
            self.link.pump()
            if self.follow_slew is not None and not self.slew_sent:
                try:
                    self.link.request(0x1A, payload=struct.pack('<f', self.follow_slew))
                    self.slew_sent = True
                    self.report(f'已设置从臂跟随限速 {self.follow_slew:g} rad/s。')
                except Exception as exc:
                    self.report(f'设置跟随限速失败：{exc}；保持固件默认 2.5 rad/s。')
            if self.stream and not self.stream_sent:
                period_ms = max(10, min(100, round(1000 / self.stream_hz)))
                try:
                    self.link.request(0x19, payload=bytes((1, period_ms)))
                    self.stream_sent = True
                    self.report(f'已开启 C 板状态流 {self.stream_hz:g} Hz；主机停止轮询。')
                except Exception as exc:
                    self.stream = False
                    self.report(f'状态流开启失败：{exc}；回退到轮询模式。')
            if self.stream:
                if self.link.stream_count != self.last_stream_count:
                    self.last_stream_count = self.link.stream_count
                    self.last_stream_time = now
                stream = self.link.stream
                age = (now - self.last_stream_time) if self.last_stream_time is not None else 0.
                fresh = stream is not None and self.last_stream_time is not None and age <= .3
                allowed = (fresh and stream['calibrated'] == 1 and
                           (stream['seen'] & self.ARM_SEEN) == self.ARM_SEEN and
                           stream['follow'] in (0, 2))
                self.following = bool(stream and stream['follow'] == 2)
                if not allowed:
                    if stream is None:
                        reason = '尚未收到状态流帧（检查串口/波特率/固件是否为状态流版）'
                    else:
                        reason = (f"seen=0x{stream['seen']:02x}（需 0x3f） follow={stream['follow']} "
                                  f"calibrated={stream['calibrated']} age={age:.2f}s")
                    if (reason != self._stream_reason or self._stream_reason_time is None or
                            now - self._stream_reason_time >= 1.0):
                        self.report(f'未发送：从臂状态流不可用（{reason}）。')
                        self._stream_reason = reason
                        self._stream_reason_time = now
                    self._stream_blocked = True
                    return
                if self._stream_blocked:
                    self._stream_blocked = False
                    self._stream_reason = None
                    self.report(f"从臂状态流恢复（seen=0x{stream['seen']:02x} "
                                f"follow={stream['follow']} age={age:.2f}s），恢复发送目标。")
                if not self.poll:
                    self.status_allowed = True
                    self.last_sent_target = None
            if (self.poll and (self.last_status_check is None or
                    now - self.last_status_check >= STATUS_PERIOD - 1e-9)):
                self.last_status_check = now
                was_allowed = self.status_allowed
                try:
                    self.status_allowed = self._query_allowed()
                except TimeoutError:
                    if not self.status_error_reported:
                        self.report('状态查询超时；保持当前发送策略并等待链路恢复，不退出。')
                        self.status_error_reported = True
                    if self.status_ok_time is None or now - self.status_ok_time > STATUS_GRACE:
                        self.status_allowed = False
                except Exception as exc:
                    self.status_allowed = False
                    if not self.status_error_reported:
                        self.report(f'状态查询失败：{exc}；暂停发送目标，继续保活。')
                        self.status_error_reported = True
                else:
                    self.status_ok_time = now
                    self.status_error_reported = False
                    if self.status_allowed and not was_allowed:
                        # The next new target may start/relatch immediately.
                        self.last_sent_target = None
                if not self.status_allowed:
                    self._poll_blocked = True
                    self.report('未发送：从臂尚未满足参考模式的使能/跟随/夹爪条件。')
                    return
                if self._poll_blocked:
                    self._poll_blocked = False
                    self.report('从臂状态恢复（轮询模式），恢复发送目标。')
            if self.poll and not self.status_allowed:
                return
            if command and command != 'quit':
                self._operator_command(command)
            try:
                s = self.leader.sample_now()
            except SafetyError as exc:
                self.leader.resume()
                self.following = False
                if not self.paused:
                    self.report(f'主臂反馈中断/不健康：{exc}；暂停发送目标，保留本地重力。')
                self.paused = True
                return
            if s is None:
                self.following = False
                self.paused = True
                return
            if self.paused:
                self.report('主臂反馈恢复，继续发送目标。')
            self.paused = False
            target = s.target
            for i, (x, lo, hi) in enumerate(zip(target, self.qmin, self.qmax)):
                if not lo <= x <= hi:
                    self.report(f'未发送：主臂 J{i} 目标 {x:+.3f} rad 超出从臂允许范围 '
                                f'[{lo:+.3f}, {hi:+.3f}] rad。')
                    return
            # Fixed-rate (reference-project style) or change + keepalive send cadence.
            if self.target_hz > 0:
                if (self.last_target_time is not None and
                        now - self.last_target_time < 1.0 / self.target_hz - 1e-9):
                    return
            elif (self.last_sent_target is not None and
                    max(abs(a - b) for a, b in zip(target, self.last_sent_target)) <= TARGET_EPS and
                    self.last_target_time is not None and
                    now - self.last_target_time < KEEPALIVE - 1e-9):
                return
            self.arm_attempted = True
            payload = struct.pack('<6f', *target)
            # Fire-and-forget at the link layer. A lost ACK must not stop the
            # six-axis stream; the 300 ms firmware timeout remains the fallback.
            self.link.write_only(0x14, payload=payload)
            self.last_sent_target = target
            self.last_target_time = now
            self.following = True
        except Exception as exc:
            self.stop(str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--joint-states-topic', default='/leader/joint_states',
                        help='actual leader controller topic (override only for an intentional ROS remapping)')
    parser.add_argument('--stream', action='store_true',
                        help='read the C board 0x8b push stream instead of polling status')
    parser.add_argument('--stream-hz', type=float, default=50.,
                        help='push stream rate (10..100 Hz, default 50)')
    parser.add_argument('--target-hz', type=float, default=0.,
                        help='fixed target rate (e.g. 30); 0 keeps change+keepalive sending')
    parser.add_argument('--no-poll', action='store_true',
                        help='with --stream: skip status polling entirely (firmware 300 ms timeout guards)')
    parser.add_argument('--follow-slew', type=float, default=None,
                        help='follow target slew limit rad/s (0.1..2.5; default firmware 2.5); '
                             'lower smooths sparse target updates')
    args = parser.parse_args()

    import serial
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from dual_arm_interfaces.msg import LeaderStatus

    rclpy.init()
    node = Node('gravity_follow')
    leader = LeaderInput(lambda: node.get_clock().now().nanoseconds)
    node.create_subscription(JointState, args.joint_states_topic,
                             lambda msg: leader.push('position', msg), qos_profile_sensor_data)
    node.create_subscription(LeaderStatus, '/leader/status',
                             lambda msg: leader.push('status', msg), qos_profile_sensor_data)
    commands = queue.Queue()

    def reader():
        try:
            while True:
                command = input().strip()
                command = command.split('#', 1)[0].strip()
                if not command:
                    continue
                commands.put((command, time.monotonic()))
                if command == 'quit':
                    leader.fail('operator quit')
                    return
        except Exception as exc:
            leader.fail(f'operator input ended: {exc}')
            commands.put(('quit', time.monotonic()))

    def receive():
        try:
            rclpy.spin(node)
        except Exception as exc:
            leader.fail(f'ROS: {exc}')
        finally:
            leader.fail('ROS input stopped')

    receiver = threading.Thread(target=receive, daemon=True)
    receiver.start()
    try:
        with serial.Serial(args.port, 115200, timeout=.01, write_timeout=.05, exclusive=True) as s:
            session = FollowSession(Link(s), leader, report=lambda msg: print(msg, flush=True),
                                    stream=args.stream, stream_hz=args.stream_hz,
                                    target_hz=args.target_hz, poll=not args.no_poll,
                                    follow_slew=args.follow_slew)
            print('空载并可靠支撑双臂，确认环境安全、参考上电版已自动使能。'
                  '主臂反馈健康且从臂满足条件后，主机自动发送变化目标，目标不变时每100ms重发；主机或主臂反馈异常停发后300ms固件退回本地重力补偿，'
                  '目标再次变化自动重新接管。跟随中可输入 open-confirm / close-confirm / '
                  'grip-confirm XOUT / payload-on-confirm / payload-off-confirm。'
                  'quit 仅退出跟随；停机用独立急停/断电。', flush=True)
            threading.Thread(target=reader, daemon=True).start()
            try:
                while not session.closed and rclpy.ok():
                    start = time.monotonic()
                    command = ''
                    try:
                        command, _received = commands.get_nowait()
                    except queue.Empty:
                        pass
                    session.tick(command)
                    time.sleep(max(0., PERIOD - (time.monotonic() - start)))
            except KeyboardInterrupt:
                pass
            finally:
                session.stop('退出/中断')
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        receiver.join(timeout=1.)
        node.destroy_node()


if __name__ == '__main__':
    main()
