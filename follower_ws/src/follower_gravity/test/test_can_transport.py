"""Offline only: no test opens a real CAN interface."""
from collections import deque
from types import SimpleNamespace
import importlib.util
from pathlib import Path
import struct
import sys

import pytest

# The transport has no ROS/Pinocchio dependency; test it independently of the
# package initializer, which imports the optional gravity-model dependency.
spec = importlib.util.spec_from_file_location(
    'can_transport_offline', Path(__file__).parents[1] / 'follower_gravity' / 'can_transport.py')
ct = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = ct
spec.loader.exec_module(ct)


def axes():
    return [dict(motor_id=i + 1, feedback_id=0x11 + i,
                 p_max=12.5, v_max=30., t_max=10.) for i in range(7)]


def frame(mid=1, data=None, **kwargs):
    result = dict(arbitration_id=mid + 0x10,
                  data=data if data is not None else bytes((mid, 128, 0, 128, 8, 0, 30, 31)),
                  dlc=8, is_extended_id=False, is_remote_frame=False,
                  is_error_frame=False, is_fd=False)
    result.update(kwargs)
    return SimpleNamespace(**result)


class Bus:
    def __init__(self):
        self.sent = []
        self.incoming = deque()
        self.respond = None
        self.closed = False

    def send(self, message):
        self.sent.append(message)
        if self.respond:
            self.incoming.extend(self.respond(message))

    def recv(self, timeout):
        return self.incoming.popleft() if self.incoming else None

    def shutdown(self):
        self.closed = True


def test_codec_endpoints_and_feedback():
    axis = axes()[0]
    assert ct.pack_mit(-12.5, -30, 0, 0, -10, axis) == bytes(8)
    assert ct.pack_mit(12.5, 30, 500, 5, 10, axis) == b'\xff' * 8
    result = ct.decode(frame().data, axis)
    assert abs(result['raw_position']) <= 12.5 / 65535
    assert abs(result['velocity']) <= 30 / 4095
    assert abs(result['torque']) <= 10 / 4095
    assert result['temperature'] == 31
    assert result['error'] == 0


@pytest.mark.parametrize('index,value', [(0, 12.51), (1, -30.01), (2, 500.01),
    (2, -1), (3, 5.01), (3, -0.01), (4, 10.01), (0, float('nan')),
    (1, float('inf')), (4, float('-inf'))])
def test_codec_rejects_instead_of_clamping(index, value):
    command = [0., 0., 0., 0., 0.]
    command[index] = value
    with pytest.raises(ValueError):
        ct.pack_mit(*command, axes()[0])


@pytest.mark.parametrize('key,value', [('p_max', 0), ('v_max', -1), ('t_max', float('nan'))])
def test_bad_limits(key, value):
    axis = axes()[0]
    axis[key] = value
    with pytest.raises(ValueError):
        ct.pack_mit(0, 0, 0, 0, 0, axis)


def test_transmit_safety_and_close():
    bus = Bus()
    transport = ct.CanTransport('never-open', axes(), .2, bus=bus)
    assert bus.sent == []
    transport.send(0, ct.pack_mit(0, 0, 0, 0, 0, axes()[0]))
    transport.special(0xFC)
    assert [m.arbitration_id for m in bus.sent] == [1, 1, 2, 3, 4, 5, 6]
    for operation in (lambda: transport.send(6, bytes(8)),
                      lambda: transport.send(0, bytes(7)),
                      lambda: transport.special(0xFC, [0, 6]),
                      lambda: transport.special(0xFE)):
        before = len(bus.sent)
        with pytest.raises(ValueError):
            operation()
        assert len(bus.sent) == before
    transport.special(0xFD, [6])
    assert bus.sent[-1].arbitration_id == 7
    assert bus.sent[-1].data == b'\xff' * 7 + b'\xfd'
    count = len(bus.sent)
    transport.close()
    transport.close()
    assert bus.closed and len(bus.sent) == count
    with pytest.raises(RuntimeError):
        transport.poll()


def test_poll_strict_matching():
    bus = Bus()
    transport = ct.CanTransport('offline', axes(), .2, bus=bus)
    for flag in ('is_extended_id', 'is_remote_frame', 'is_error_frame', 'is_fd'):
        bus.incoming.append(frame(**{flag: True}))
    bus.incoming.extend([frame(dlc=7), frame(arbitration_id=18),
                         frame(data=bytes((2, 128, 0, 128, 8, 0, 30, 31)))])
    assert transport.poll() == {}
    bus.incoming.extend([frame(), frame(6)])
    result = transport.poll()
    assert set(result) == {0, 5}
    assert result[0]['stamp'] > 0
    assert transport.poll() == {}


@pytest.mark.parametrize('low_byte', [0x33, 0xCC])
def test_real_mit_position_low_byte_is_not_an_opcode(low_byte):
    bus = Bus()
    transport = ct.CanTransport('offline', axes(), .2, bus=bus)
    payload = bytes((1, 128, low_byte, 128, 8, 0, 30, 31))
    assert ct.decode(payload, axes()[0])['raw_position'] > 0
    bus.incoming.append(frame(data=payload))
    assert set(transport.poll()) == {0}


def test_register_matching_and_preserved_mit():
    bus = Bus()
    transport = ct.CanTransport('offline', axes(), .2, bus=bus)
    response = bytes((1, 0, 0x33, 0x50)) + struct.pack('<f', 1.25)
    stale = frame(data=response[:4] + struct.pack('<f', 999))
    bus.incoming.append(stale)
    bus.respond = lambda message: [frame(), frame(data=response, arbitration_id=18),
                                   frame(data=bytes((1, 0, 0x33, 0x51)) + response[4:]),
                                   frame(data=response)]
    assert transport.read_float(1, 0x50) == 1.25
    request = bus.sent[0]
    assert request.arbitration_id == 0x7FF
    assert request.data == bytes((1, 0, 0x33, 0x50, 0, 0, 0, 0))
    assert set(transport.poll()) == {0}


def test_register_timeout_and_bus_errors_propagate():
    bus = Bus()
    transport = ct.CanTransport('offline', axes(), .2, bus=bus)
    with pytest.raises(TimeoutError):
        transport.read_register(1, 0x50)
    def fail(message):
        raise OSError('injected IO failure')
    bus.send = fail
    with pytest.raises(OSError, match='injected IO failure'):
        transport.send(0, bytes(8))


def test_six_axis_profile_and_nonfinite_register():
    bus = Bus()
    with ct.CanTransport('offline', axes()[:6], .2, bus=bus) as transport:
        transport.special(0xFD)
        assert [m.arbitration_id for m in bus.sent] == [1, 2, 3, 4, 5, 6]
        bus.respond = lambda message: [frame(data=bytes((1, 0, 0x33, 0x50)) +
                                                   struct.pack('<f', float('nan')))]
        with pytest.raises(ValueError, match='Nonfinite'):
            transport.read_float(1, 0x50)
    assert bus.closed


def test_register_deadline_with_continuous_unrelated_frames(monkeypatch):
    bus = Bus()
    transport = ct.CanTransport('offline', axes(), .2, bus=bus)
    now = [0.]
    monkeypatch.setattr(ct.time, 'monotonic', lambda: now[0])
    def receive(timeout):
        if timeout == 0:
            return None
        now[0] += .01
        return frame(2)
    bus.recv = receive
    with pytest.raises(TimeoutError):
        transport.read_register(1, 0x50)
    assert now[0] <= .051


def test_lock_paths_match_leader_fnv_and_kernel_identity(monkeypatch):
    monkeypatch.setattr(ct.socket, 'if_nametoindex', lambda name: 2)
    monkeypatch.setattr(ct.os, 'stat', lambda path: SimpleNamespace(st_dev=4, st_ino=5))
    identity = b'socketcan:4:5:2'
    h = 14695981039346656037
    for b in identity:
        h = ((h ^ b) * 1099511628211) % (1 << 64)
    assert ct._lock_paths('alias') == (f'/tmp/dual_arm_leader_{h:016x}.lock',
                                      '/tmp/follower_socketcan_4_5_2.lock')


def test_exclusive_lock_conflicts_without_opening_socket(tmp_path, monkeypatch):
    paths = (str(tmp_path / 'leader.lock'), str(tmp_path / 'follower.lock'))
    monkeypatch.setattr(ct, '_lock_paths', lambda device: paths)
    created = []
    def open_fake(device, timeout):
        bus = Bus()
        created.append(bus)
        return bus
    monkeypatch.setattr(ct, '_SocketBus', open_fake)
    first = ct.CanTransport('offline', axes(), .2)
    with pytest.raises(BlockingIOError):
        ct.CanTransport('alias', axes(), .2)
    assert len(created) == 1
    first.close()
    with ct.CanTransport('alias', axes(), .2):
        assert len(created) == 2
