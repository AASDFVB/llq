"""Exercise real ROS adapter callbacks with an in-memory ROS facade, no DDS/device.

The facade replaces only ROS transport/types, not MirrorNode policy or links.
Full DDS launch smoke belongs to tools/mock_smoke.py.
"""
import copy
import json
import sys
from dataclasses import replace
from types import ModuleType, SimpleNamespace as NS
import pytest
from dual_arm_teleop import node as adapter
from dual_arm_teleop.protocol import CMD_ESTOP, CMD_ENABLE, CMD_DISABLE
from test_core import Clock


class JointState:
    def __init__(self):
        self.header = NS(stamp=NS(sec=0, nanosec=0))
        self.name, self.position, self.velocity = [], [], []


class String:
    def __init__(self, data=''): self.data = data


@pytest.fixture
def run_node(monkeypatch):
    clock = Clock()
    overrides = {}
    monkeypatch.setattr(adapter, 'time', NS(monotonic=clock))
    class Publisher:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(copy.deepcopy(msg))
    class Node:
        def __init__(self, name): self.publishers = {}; self.services = {}; self.subscriptions = {}
        def declare_parameter(self, name, default, **kwargs):
            return NS(value=overrides.get(name, default))
        def create_publisher(self, kind, topic, depth):
            publisher = Publisher(); self.publishers[topic] = publisher; return publisher
        def create_subscription(self, kind, topic, callback, qos): self.subscriptions[topic] = callback
        def create_service(self, kind, name, callback): self.services[name] = callback
        def create_timer(self, period, callback):
            assert period == .02
            return NS(cancel=lambda: None)
        def get_clock(self): return NS(now=lambda: NS(to_msg=lambda: NS(sec=int(clock()), nanosec=0)))
        def get_logger(self): return NS(error=lambda message: None)
        def destroy_node(self): pass
    modules = {
        'rclpy': {'init': lambda args=None: None, 'ok': lambda: True, 'shutdown': lambda: None},
        'rclpy.node': {'Node': Node}, 'rclpy.qos': {'qos_profile_sensor_data': object()},
        'rcl_interfaces.msg': {'ParameterDescriptor': lambda **kwargs: NS(**kwargs)},
        'sensor_msgs.msg': {'JointState': JointState}, 'std_msgs.msg': {'String': String},
        'std_srvs.srv': {'SetBool': object(), 'Trigger': object()},
        'dual_arm_interfaces.msg': {'LeaderStatus': object()},
    }
    for name, attrs in modules.items():
        module = ModuleType(name); module.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, module)
    def run(check, parameters=None):
        overrides.update(parameters or {})
        sys.modules['rclpy'].spin = lambda node: check(node, clock)
        adapter.main([])
    return run


def messages(stamp=1, **changes):
    names = ['joint' + str(i + 1) for i in range(7)]
    position = JointState()
    position.header.stamp.nanosec = stamp
    position.name, position.position = names, [0.] * 7
    status = NS(header=NS(stamp=NS(sec=0, nanosec=stamp)), joint_names=names,
                valid=[True] * 7, feedback_age=[0.] * 7, error_code=[1] * 7,
                temperature=[25.] * 7, fault=False, mode='gravity')
    status.__dict__.update(changes)
    return position, status


def publish(node, stamp=1, **changes):
    position, status = messages(stamp, **changes)
    node.subscriptions['/leader/joint_states'](position)
    node.subscriptions['/leader/status'](status)


def call(node, name, data=None):
    return node.services[name](NS(data=data), NS())


def test_status_exposes_raw_follower_without_enabling(run_node):
    def check(node, clock):
        clock.advance(.02)
        node.tick()
        d = json.loads(node.publishers['/teleop/state'].messages[-1].data)
        assert d['follower_raw']['state'] == 0
        assert d['follower_raw']['stop_reason'] == 0
        assert d['follower_raw']['flags'] == 0
        assert d['follower_raw']['age'] >= 0
        assert len(d['follower_raw']['position']) == 7
        assert not any(cmd == CMD_ENABLE for cmd, payload in node.link.commands)
    run_node(check)


def test_matching_callbacks_require_exact_stamp_and_do_not_refresh_age(run_node):
    def check(node, clock):
        position, status = messages()
        node.leader('position', position)
        clock.advance(.1)
        status.header.stamp.nanosec = 2
        node.leader('status', status)
        assert node.core.leader is None
        status.header.stamp.nanosec = 1
        node.leader('status', status)
        assert node.core.leader.received_at == 100.
        assert node.core.leader.error == (1,) * 7  # DM enabled is not a fault
        clock.advance(.11)
        assert not node.core._leader_ok(node.core.leader, clock())
    run_node(check)


@pytest.mark.parametrize('change', [
    {'fault': True}, {'mode': 'passive'}, {'mode': 'hold'}, {'mode': 'disabled'},
    {'mode': ''}, {'mode': 'Gravity'}, {'mode': 'gravity '}, {'mode': None},
    {'valid': []}, {'valid': [False] * 7},
    {'error_code': []}, {'error_code': [2] * 7},
])
def test_unmatched_fault_status_immediately_estops_and_latches(run_node, change):
    def check(node, clock):
        _, status = messages(**change)
        node.leader('status', status)  # deliberately NO matching joint state
        assert node.core.state == 'STOPPED'
        assert node.link.commands == [(CMD_ESTOP, b'')]
        node.leader('status', status)
        assert len(node.link.commands) == 1  # no uncontrolled ESTOP flood
        assert not call(node, '~/follow', True).success
    run_node(check)


def test_mock_adapter_lifecycle_freeze_reset_and_explicit_disable(run_node):
    def check(node, clock):
        assert node.link.sample.state == 0
        assert not node.link.commands
        assert not call(node, '~/enable', True).success
        publish(node)
        clock.advance()
        node.tick()
        assert call(node, '~/enable', True).success
        assert node.link.commands[-1] == (CMD_ENABLE, b'\x7f')
        assert node.core.state == 'IDLE'
        clock.advance()
        node.tick()  # consume ENABLE ACK and actual HOLD feedback
        assert call(node, '~/follow', True).success
        clock.advance()
        publish(node, 2)
        node.tick()
        assert node.core.state == 'FOLLOWING'
        state = json.loads(node.state_pub.messages[-1].data)
        assert state['tracking_error'] == [0.] * 7
        assert node.js_pub.messages[-1].position == [0.] * 7
        assert call(node, '~/follow', False).success
        assert node.core.state == 'STOPPED'
        assert node.link.commands[-1][0] == CMD_ESTOP
        clock.advance()
        node.tick()  # receive actual stopped STATUS
        assert call(node, '~/reset').success
        assert node.core.state == 'STOPPED'  # command submission != recovery
        clock.advance()
        publish(node, 3)
        node.tick()
        assert node.core.state == 'IDLE'  # ACK + new healthy STATUS, never follow
        assert not call(node, '~/follow', True).success  # reset leaves mock disabled
        assert call(node, '~/enable', False).success
        assert node.link.commands[-1] == (CMD_DISABLE, b'\x7f')
    run_node(check)


@pytest.mark.parametrize('mode', ['passive', 'hold', 'disabled', '', 'Gravity', 'gravity ', None])
def test_non_gravity_status_stops_following_before_position_arrives(run_node, mode):
    def check(node, clock):
        publish(node)
        clock.advance()
        node.tick()
        assert call(node, '~/enable', True).success
        clock.advance()
        node.tick()
        assert call(node, '~/follow', True).success
        clock.advance()
        publish(node, 2)
        node.tick()
        assert node.core.state == node.core.FOLLOWING
        previous = node.core.leader
        _, status = messages(3, mode=mode)
        node.leader('status', status)  # no matching position: fail immediately
        assert node.core.state == node.core.STOPPED
        assert node.core.reason == 'leader_status_unhealthy'
        assert node.core.leader is previous
        assert node.link.commands[-1] == (CMD_ESTOP, b'')
        assert not call(node, '~/follow', True).success
    run_node(check)


def test_unmatched_status_cannot_keep_enabled_arm_alive(run_node):
    def check(node, clock):
        publish(node)
        clock.advance()
        node.tick()
        assert call(node, '~/enable', True).success
        clock.advance()
        node.tick()
        for stamp in range(2, 15):
            clock.advance()
            _, status = messages(stamp)
            node.leader('status', status)  # no fresh matched position
            node.tick()
        assert node.core.state == 'STOPPED'
        assert any(cmd == CMD_ESTOP for cmd, _ in node.link.commands)
    run_node(check)


def test_home_service_requires_enabled_follower_and_sends_joint_home_trajectory(run_node):
    def check(node, clock):
        node.link.sample = replace(node.link.sample, position=(.2, 0., 0., 0., 0., 0., 0.))
        node.link.target = node.link.sample.position
        publish(node)
        clock.advance(); node.tick()
        assert not node.services['~/home'](NS(), NS()).success  # disabled follower
        assert node.core.state == node.core.IDLE
        assert call(node, '~/enable', True).success
        clock.advance(); node.tick()
        assert node.core.follower.state == 1
        response = node.services['~/home'](NS(), NS())
        assert response.success
        assert node.core.state == node.core.HOMING
        assert not call(node, '~/follow', True).success  # follow is blocked while homing
        clock.advance(); node.tick()
        assert 0. < node.link.target[0] < .2
        assert node.core.state == node.core.HOMING
        assert not any(cmd == CMD_ESTOP for cmd, _ in node.link.commands)
    run_node(check)


def test_low_rate_targets_preserve_wire_step_and_freshness(run_node):
    def check(node, clock):
        assert node.core.hold_joints == ()
        publish(node)
        clock.advance(); node.tick()
        assert call(node, '~/enable', True).success
        clock.advance(); node.tick()
        assert call(node, '~/follow', True).success
        # Leader moves while target cadence is 10Hz; no hidden 50Hz accumulation.
        previous = node.link.target
        changes = []
        for stamp in range(2, 32):
            clock.advance()
            position, status = messages(stamp)
            position.position = [.3, -.3, .3, -.3, .3, -.3, .3]
            node.leader('position', position); node.leader('status', status)
            node.tick()
            current = node.link.target
            if current != previous:
                assert max(abs(a-b) for a, b in zip(current, previous)) <= .005 + 1e-12
                changes.append(clock())
                previous = current
        assert 4 <= len(changes) <= 7
        assert all(b-a >= .1 - 1e-9 for a, b in zip(changes, changes[1:]))
        # Enabled arm still checks freshness on every 50Hz safety tick.
        clock.advance(.201); node.tick()
        assert node.core.state == 'STOPPED'
    run_node(check, {'follower_target_hz': 10., 'max_velocity': .05, 'hold_joints': []})


def test_radio_slot_defers_target_without_accumulating_wire_step(run_node, monkeypatch):
    from dual_arm_teleop.link import MockFollowerLink
    class Radio(MockFollowerLink):
        def __init__(self, **kw):
            super().__init__(clock=kw['clock'])
            self.allow_target = False
        def target_ready(self):
            return self.allow_target
    monkeypatch.setattr(adapter, 'SerialFollowerLink', Radio)
    def check(node, clock):
        publish(node)
        clock.advance(); node.tick()
        assert call(node, '~/enable', True).success
        clock.advance(); node.tick()
        assert call(node, '~/follow', True).success
        for stamp in range(2, 8):
            clock.advance()
            p, s = messages(stamp)
            p.position = [.2, -.2, .2, .2, .2, .2, .2]
            node.leader('position', p); node.leader('status', s)
            node.tick()
            assert node.link.target == (0.,) * 7
        node.link.allow_target = True
        clock.advance(); node.tick()
        assert all(0 < abs(q) <= .005 for q in node.link.target)
        previous = node.link.target
        clock.advance(); node.tick()
        assert node.link.target == previous  # no catch-up burst
    run_node(check, {'mock': False, 'follower_port': '/dev/fake-radio',
        'follower_target_hz': 10., 'max_velocity': .05, 'hold_joints': []})


def test_serial_transport_parameters_are_declared_and_connected(run_node, monkeypatch):
    from dual_arm_teleop.link import MockFollowerLink
    captured = {}
    def serial_link(**kwargs):
        captured.update(kwargs)
        return MockFollowerLink(clock=kwargs['clock'])
    monkeypatch.setattr(adapter, 'SerialFollowerLink', serial_link)
    def check(node, clock):
        assert captured['port'] == '/dev/explicit-radio'
        assert captured['baud'] == 115200
        assert captured['follower_transport'] == 'wireless_uart'
        assert captured['status_hz'] == 10.
        assert node.target_period == .1
        assert node.core.hold_joints == ()
        assert node.core.follower_timeout == .2
    run_node(check, {'mock': False, 'follower_port': '/dev/explicit-radio',
        'follower_transport': 'wireless_uart', 'follower_baud': 115200,
        'follower_status_hz': 10., 'follower_target_hz': 10., 'hold_joints': []})
