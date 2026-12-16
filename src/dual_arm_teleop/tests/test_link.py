import os
import struct
import pytest
from dual_arm_teleop.link import SerialFollowerLink, MockFollowerLink, LinkError
from dual_arm_teleop.protocol import (crc16, build_frame, StreamParser, parse_status,
    CMD_ENABLE, CMD_SET_TARGET, CMD_ESTOP, RSP_ACK, RSP_NACK, RSP_STATUS)
from test_core import Clock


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


def test_crc_golden_and_fragmented_corrupt_recovery():
    assert crc16(b'123456789') == 0x29B1
    parser = StreamParser()
    frame = build_frame(CMD_ENABLE, 9, b'\x7f')
    assert parser.feed(b'noise' + frame[:3]) == []
    assert parser.feed(frame[3:]) == [(CMD_ENABLE, 9, b'\x7f')]
    broken = bytearray(frame); broken[-1] ^= 1
    assert parser.feed(broken + frame) == [(CMD_ENABLE, 9, b'\x7f')]


def test_ack_requires_both_sequence_and_command():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    key = link.command(CMD_ENABLE, b'\x7f')
    seq, cmd = key
    io.rx.extend(build_frame(RSP_ACK, seq, bytes((CMD_ESTOP, 0))))
    link.poll()
    assert key in link.pending
    io.rx.extend(build_frame(RSP_ACK, (seq + 100) % 256, bytes((cmd, 0))))
    link.poll()
    assert key in link.pending
    io.rx.extend(build_frame(RSP_ACK, seq, bytes((cmd, 0))))
    link.poll()
    assert key not in link.pending
    assert list(link.completed) == [key]


def test_ack_timeout_no_blind_retry():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    link.command(CMD_ENABLE, b'\x7f')
    clock.advance(.5)
    with pytest.raises(LinkError, match='no retry'):
        link.poll()
    frames = [frame for data in io.writes for frame in StreamParser().feed(data)]
    assert sum(cmd == CMD_ENABLE for cmd, _, _ in frames) == 1


def test_target_nonblocking_but_nack_is_fatal():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    seq, cmd = link.set_target((0.,) * 7)
    assert not link.pending
    io.rx.extend(build_frame(RSP_NACK, seq, bytes((cmd, 4))))
    with pytest.raises(LinkError, match='NACK'):
        link.poll()


def test_status_reception_only_changes_timestamp_on_received_frame():
    clock, io = Clock(), Transport()
    link = SerialFollowerLink(clock=clock, transport=io)
    assert link.poll() == []
    io.rx.extend(build_frame(RSP_STATUS, 0, status()))
    sample, = link.poll()
    assert sample.received_at == clock()
    assert sample.position[6] == pytest.approx(.006)
    clock.advance()
    assert link.poll() == []
    assert sample.received_at == 100.


def test_port_must_be_explicit_before_any_discovery():
    with pytest.raises(ValueError, match='explicit'):
        SerialFollowerLink(clock=Clock())


def test_mock_does_not_auto_enable():
    clock = Clock(); link = MockFollowerLink(clock=clock)
    assert link.sample.state == 0
    with pytest.raises(LinkError): link.set_target((0.,) * 7)
    link.command(CMD_ENABLE)
    link.set_target((.1,) * 7)
    clock.advance()
    assert link.poll()[0].position == pytest.approx((.005,) * 7)
    link.command(CMD_ESTOP)
    assert link.sample.state == 3
    link.close()
    assert link.closed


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
        seq, cmd = link.command(CMD_ENABLE, b'\x7f')
        assert StreamParser().feed(os.read(master, 4096)) == [(cmd, seq, b'\x7f')]
        os.write(master, build_frame(RSP_ACK, seq, bytes((cmd, 0))) + build_frame(RSP_STATUS, seq, status()))
        samples = link.poll()
        assert len(samples) == 1
        assert (seq, cmd) in link.completed
    finally:
        link.close()
        os.close(master)
