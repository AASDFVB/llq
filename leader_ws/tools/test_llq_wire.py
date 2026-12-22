"""Wire-seam tests for llq_wire (read-only probe + offline protocol check).

Hardware-free: injected transports, monkeypatched serial module, real PTY only.
The legacy control surface (command/set_target/MockFollowerLink/usb_cdc
identity) was removed with the mirror path; these tests lock that in.
"""
import os
import stat
import struct
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llq_wire.link import SerialFollowerLink, LinkError
from llq_wire.protocol import (crc16, build_frame, StreamParser, parse_status,
    CMD_GET_STATUS, CMD_ENABLE, RSP_ACK, RSP_NACK, RSP_STATUS)


class Clock:
    def __init__(self): self.now = 100.
    def __call__(self): return self.now
    def advance(self, dt=.02): self.now += dt


class Transport:
    def __init__(self): self.rx, self.writes, self.closed = bytearray(), [], False
    @property
    def in_waiting(self): return len(self.rx)
    def read(self, n):
        data = bytes(self.rx[:n]); del self.rx[:n]; return data
    def write(self, data): self.writes.append(data); return len(data)
    def close(self): self.closed = True


def status():
    return b'\x01\x00\x00' + b''.join(struct.pack('<ihhb', 1000 * i, 2, 3, 25) for i in range(7))


def frames(io):
    return [frame for data in io.writes for frame in StreamParser().feed(data)]


def test_crc_golden_and_fragmented_corrupt_recovery():
    assert crc16(b'123456789') == 0x29B1
    parser = StreamParser()
    frame = build_frame(CMD_ENABLE, 9, b'\x7f')
    assert parser.feed(b'noise' + frame[:3]) == []
    assert parser.feed(frame[3:]) == [(CMD_ENABLE, 9, b'\x7f')]
    broken = bytearray(frame); broken[-1] ^= 1
    assert parser.feed(broken + frame) == [(CMD_ENABLE, 9, b'\x7f')]


def test_parser_drops_oversized_length_field():
    parser = StreamParser()
    assert parser.feed(bytes((0xAA, 8, 1, 200))) == []
    assert parser.feed(build_frame(CMD_GET_STATUS, 2)) == [(CMD_GET_STATUS, 2, b'')]


def test_status_frame_decodes_seven_joints():
    sample = parse_status(status(), 1.0)
    assert sample.state == 1 and sample.stop_reason == 0 and sample.flags == 0
    assert len(sample.position) == 7 and sample.position[6] == pytest.approx(.006)
    assert sample.velocity == pytest.approx((.02,) * 7)
    assert sample.temperature == pytest.approx((25.,) * 7)


def test_parse_status_rejects_wrong_length():
    with pytest.raises(ValueError):
        parse_status(status()[:-1], 1.0)


def test_poll_sends_get_status_at_configured_rate():
    for hz in (10., 20.):
        clock, io = Clock(), Transport()
        link = SerialFollowerLink(clock=clock, transport=io, status_hz=hz)
        link.poll()
        clock.advance(1. / hz - .001); link.poll()
        assert len(frames(io)) == 1
        clock.advance(.002); link.poll()
        assert len(frames(io)) == 2
        assert all(cmd == CMD_GET_STATUS for cmd, _, _ in frames(io))


def test_poll_returns_only_status_and_ignores_ack_nack():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    assert link.poll() == []
    io.rx.extend(build_frame(RSP_ACK, 0, bytes((CMD_GET_STATUS, 0))))
    io.rx.extend(build_frame(RSP_NACK, 1, bytes((CMD_ENABLE, 4))))
    assert link.poll() == []
    io.rx.extend(build_frame(RSP_STATUS, 2, status()))
    sample, = link.poll()
    assert sample.position[6] == pytest.approx(.006)


def test_status_reception_only_changes_timestamp_on_received_frame():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    io.rx.extend(build_frame(RSP_STATUS, 0, status()))
    sample, = link.poll()
    assert sample.received_at == clock()
    clock.advance()
    assert link.poll() == []
    assert sample.received_at == 100.


def test_read_only_surface_has_no_control_api():
    link = SerialFollowerLink(clock=Clock(), transport=Transport())
    for removed in ('command', 'set_target', 'target_ready'):
        assert not hasattr(link, removed)
    import llq_wire.link as module
    assert not hasattr(module, 'MockFollowerLink')


def test_port_must_be_explicit_before_any_discovery():
    with pytest.raises(ValueError, match='explicit'):
        SerialFollowerLink(clock=Clock())


@pytest.mark.parametrize('options', [{'status_hz': 0}, {'status_hz': float('nan')},
                                     {'status_hz': 50}, {'baud': 0}])
def test_invalid_parameters_before_io(options):
    with pytest.raises(ValueError):
        SerialFollowerLink(clock=Clock(), **options)


def fake_serial(monkeypatch, identity):
    io = Transport()
    io.fileno = lambda: 999
    opened = []
    serial = ModuleType('serial')
    serial.Serial = lambda *a, **kw: (opened.append((a, kw)) or io)
    tools = ModuleType('serial.tools')
    tools.list_ports = NS(comports=lambda: [NS(device='/dev/fake-radio', vid=identity[0], pid=identity[1])])
    monkeypatch.setitem(sys.modules, 'serial', serial)
    monkeypatch.setitem(sys.modules, 'serial.tools', tools)
    device = NS(st_mode=stat.S_IFCHR | 0o600, st_rdev=os.makedev(240, 123))
    monkeypatch.setattr(os, 'stat', lambda path: device)
    monkeypatch.setattr(os, 'fstat', lambda fd: device)
    return io, opened


def test_leader_forbidden_before_serial_open(monkeypatch):
    _, opened = fake_serial(monkeypatch, (0x2E88, 0x4603))
    with pytest.raises(ValueError, match='forbidden'):
        SerialFollowerLink(clock=Clock(), port='/dev/fake-alias')
    assert not opened


def test_wireless_module_uses_exclusive_rdev_lock(monkeypatch):
    io, opened = fake_serial(monkeypatch, (0x2E3C, 0x5740))
    first = SerialFollowerLink(clock=Clock(), port='/dev/fake-alias')
    try:
        assert opened[0][1]['exclusive'] is True
        assert opened[0][0][1] == 115200
        assert first._lock.name.endswith('rdev_240_123.lock')
        with pytest.raises(BlockingIOError):
            SerialFollowerLink(clock=Clock(), port='/dev/another-alias')
    finally:
        first.close()
    assert io.closed


def test_explicit_path_must_be_character_device(monkeypatch):
    _, opened = fake_serial(monkeypatch, (0x2E3C, 0x5740))
    monkeypatch.setattr(os, 'stat', lambda path: NS(st_mode=stat.S_IFREG, st_rdev=0))
    with pytest.raises(ValueError, match='character device'):
        SerialFollowerLink(clock=Clock(), port='/dev/fake-alias')
    assert not opened


def test_pty_crc_roundtrip_without_device_discovery():
    """A real Linux PTY is safe: inject fd transport, never open a device path."""
    master, slave = os.openpty()
    import tty
    tty.setraw(slave)
    os.set_blocking(master, False)
    os.set_blocking(slave, False)

    class PTYTransport:
        in_waiting = 4096
        def read(self, n):
            try: return os.read(slave, n)
            except BlockingIOError: return b''
        def write(self, data): return os.write(slave, data)
        def close(self): os.close(slave)

    link = SerialFollowerLink(clock=Clock(), transport=PTYTransport())
    try:
        link.poll()
        cmd, seq, _ = StreamParser().feed(os.read(master, 4096))[0]
        assert cmd == CMD_GET_STATUS
        os.write(master, build_frame(RSP_STATUS, seq, status()))
        samples = link.poll()
        assert len(samples) == 1
        assert samples[0].position[6] == pytest.approx(.006)
    finally:
        link.close()
        os.close(master)


def test_partial_write_is_reported():
    class ShortTransport(Transport):
        def write(self, data): self.writes.append(data); return len(data) - 1

    link = SerialFollowerLink(clock=Clock(), transport=ShortTransport())
    with pytest.raises(LinkError, match='partial'):
        link.poll()
