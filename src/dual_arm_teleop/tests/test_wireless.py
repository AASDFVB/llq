"""Hardware-free transport selection, identity handshake and rate regressions."""
import os
import stat
import sys
from types import ModuleType, SimpleNamespace as NS

import pytest
from dual_arm_teleop.link import SerialFollowerLink, LinkError
from dual_arm_teleop.protocol import (build_frame, StreamParser, CMD_GET_STATUS,
    CMD_ENABLE, CMD_ESTOP, RSP_STATUS, RSP_ACK)
from test_core import Clock
from test_link import Transport, status


def frames(io):
    return [frame for data in io.writes for frame in StreamParser().feed(data)]


def test_wireless_only_readonly_probe_until_matching_crc_status():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io, follower_transport='wireless_uart', status_hz=10.)
    for cmd in (CMD_ENABLE, CMD_ESTOP):
        with pytest.raises(LinkError, match='handshake'): link.command(cmd)
    with pytest.raises(LinkError): link.set_target((0.,) * 7)
    assert not io.writes
    assert not link.poll()
    cmd, seq, _ = frames(io)[0]
    assert cmd == CMD_GET_STATUS
    io.rx.extend(build_frame(RSP_ACK, seq, bytes((CMD_GET_STATUS, 0))))
    io.rx.extend(build_frame(RSP_STATUS, (seq + 1) % 256, status()))
    broken = bytearray(build_frame(RSP_STATUS, seq, status())); broken[-1] ^= 1
    io.rx.extend(broken)
    link.poll()
    assert not link.verified
    # Informational uncalibrated flag is defined by existing firmware.
    payload = status()[:2] + b'\x08' + status()[3:]
    io.rx.extend(build_frame(RSP_STATUS, seq, payload))
    assert len(link.poll()) == 1
    assert link.verified
    link.command(CMD_ENABLE)
    assert frames(io)[-1][0] == CMD_ENABLE


@pytest.mark.parametrize('payload', [b'bad', b'\x09' + status()[1:], status()[:2] + b'\x80' + status()[3:]])
def test_wireless_bad_status_latches_handshake_failure(payload):
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io, follower_transport='wireless_uart')
    link.poll()
    io.rx.extend(build_frame(RSP_STATUS, frames(io)[0][1], payload))
    with pytest.raises(LinkError, match='invalid handshake'): link.poll()
    with pytest.raises(LinkError): link.command(CMD_ENABLE)


def test_wireless_timeout_reprobes_at_status_rate_but_no_controls():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io, follower_transport='wireless_uart')
    link.poll()
    clock.advance(.2)
    link.poll()
    assert len(frames(io)) == 2  # re-probe at status rate, not a single fire-and-forget
    clock.advance(.8)
    with pytest.raises(LinkError, match='timeout'): link.poll()
    with pytest.raises(LinkError): link.command(CMD_ESTOP)
    assert all(cmd == CMD_GET_STATUS for cmd, _, _ in frames(io))


def test_wireless_targets_wait_half_status_period_to_avoid_same_slot_burst():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io, follower_transport='wireless_uart', status_hz=10.)
    link.poll()
    io.rx.extend(build_frame(RSP_STATUS, frames(io)[0][1], status()))
    link.poll()
    assert not link.target_ready()
    clock.advance(.04)
    assert not link.target_ready()
    clock.advance(.011)
    assert link.target_ready()
    clock.advance(.05)
    link.poll()
    assert not link.target_ready()


def test_usb_target_timing_is_unchanged():
    link = SerialFollowerLink(clock=Clock(), transport=Transport())
    link.poll()
    assert link.target_ready()


def test_configurable_status_rate_keeps_default():
    for hz in (10., 20.):
        clock, io = Clock(), Transport()
        link = SerialFollowerLink(clock=clock, transport=io, status_hz=hz)
        link.poll()
        clock.advance(1. / hz - .001); link.poll()
        assert len(frames(io)) == 1
        clock.advance(.002); link.poll()
        assert len(frames(io)) == 2


@pytest.mark.parametrize('options', [{'follower_transport': 'auto'}, {'status_hz': 0},
    {'status_hz': float('nan')}, {'status_hz': 50}, {'baud': 0}])
def test_invalid_parameters_before_io(options):
    with pytest.raises(ValueError): SerialFollowerLink(clock=Clock(), **options)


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


@pytest.mark.parametrize('mode', ['usb_cdc', 'wireless_uart'])
def test_leader_forbidden_before_serial_open(monkeypatch, mode):
    _, opened = fake_serial(monkeypatch, (0x2E88, 0x4603))
    with pytest.raises(ValueError, match='forbidden'):
        SerialFollowerLink(clock=Clock(), port='/dev/fake-alias', follower_transport=mode)
    assert not opened


def test_usb_remains_strict_and_wireless_uses_exclusive_rdev_lock(monkeypatch):
    io, opened = fake_serial(monkeypatch, (0x1A86, 0x7523))
    with pytest.raises(ValueError, match='cafe:4001'):
        SerialFollowerLink(clock=Clock(), port='/dev/fake-alias')
    assert not opened
    first = SerialFollowerLink(clock=Clock(), port='/dev/fake-alias', follower_transport='wireless_uart')
    try:
        assert opened[0][1]['exclusive'] is True
        assert opened[0][0][1] == 115200
        assert first._lock.name.endswith('rdev_240_123.lock')
        with pytest.raises(BlockingIOError):
            SerialFollowerLink(clock=Clock(), port='/dev/another-alias', follower_transport='wireless_uart')
    finally:
        first.close()
    assert io.closed


def test_usb_cafe_device_preserves_immediate_existing_controls(monkeypatch):
    io, opened = fake_serial(monkeypatch, (0xCAFE, 0x4001))
    link = SerialFollowerLink(clock=Clock(), port='/dev/fake-alias')
    try:
        link.command(CMD_ENABLE)
        assert frames(io)[0][0] == CMD_ENABLE
        assert link.verified
    finally:
        link.close()


def test_explicit_path_must_be_character_device(monkeypatch):
    _, opened = fake_serial(monkeypatch, (0xCAFE, 0x4001))
    monkeypatch.setattr(os, 'stat', lambda path: NS(st_mode=stat.S_IFREG, st_rdev=0))
    with pytest.raises(ValueError, match='character device'):
        SerialFollowerLink(clock=Clock(), port='/dev/fake-alias')
    assert not opened
