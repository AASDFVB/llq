"""FollowerLink seam: deterministic mock and explicitly selected serial adapter.

poll() returns only newly received STATUS. Control transactions are nonblocking,
matched on (seq, command), expire after 500ms, and are NEVER retransmitted.
"""
from collections import deque
from dataclasses import replace
import math
import os
import stat
import struct
from typing import Protocol
from .core import FollowerSample, finite7
from .protocol import (CMD_SET_TARGET, CMD_ENABLE, CMD_DISABLE, CMD_ESTOP,
                       CMD_RESET_STOP, CMD_GET_STATUS, RSP_STATUS, RSP_ACK,
                       RSP_NACK, StreamParser, build_frame, parse_status)


class LinkError(RuntimeError):
    pass


class FollowerLink(Protocol):
    def poll(self): ...
    def command(self, cmd, payload=b''): ...
    def set_target(self, q): ...
    def close(self): ...


class SerialFollowerLink:
    def __init__(self, *, clock, port=None, baud=115200, transport=None,
                 follower_transport='usb_cdc', status_hz=20., handshake_timeout=1.):
        if follower_transport not in ('usb_cdc', 'wireless_uart'):
            raise ValueError('follower_transport must be usb_cdc or wireless_uart')
        if not math.isfinite(status_hz) or not 0 < status_hz <= 20:
            raise ValueError('follower_status_hz must be in (0, 20]')
        if not math.isfinite(handshake_timeout) or handshake_timeout <= 0:
            raise ValueError('handshake_timeout must be positive and finite')
        if type(baud) is not int or baud <= 0:
            raise ValueError('follower_baud must be a positive integer')
        self.clock = clock
        self.status_period = 1. / status_hz
        self.stagger_targets = follower_transport == 'wireless_uart'
        self._lock = None
        self.verified = follower_transport == 'usb_cdc'
        self.handshake_deadline = clock() + handshake_timeout
        self.handshake_request = None
        self.handshake_failed = False
        if transport is None:
            if not port:
                raise ValueError('serial mode requires explicit follower_port')
            import fcntl
            import serial
            from serial.tools import list_ports
            resolved = os.path.realpath(port)
            device = os.stat(resolved)
            if not stat.S_ISCHR(device.st_mode):
                raise ValueError('follower_port must resolve to a character device')
            # Compare device identity, not path spelling: by-id and other aliases
            # cannot evade either the leader rejection or the process lock.
            selected = []
            for candidate in list_ports.comports():
                try:
                    if os.stat(candidate.device).st_rdev == device.st_rdev:
                        selected.append(candidate)
                except OSError:
                    continue
            identities = {(p.vid, p.pid) for p in selected}
            if (0x2E88, 0x4603) in identities:
                raise ValueError('leader USB 2e88:4603 is forbidden')
            if follower_transport == 'usb_cdc' and identities != {(0xCAFE, 0x4001)}:
                raise ValueError('selected port is not follower USB cafe:4001; refusing leader/unknown tty')
            lock = f'/tmp/dual_arm_follower_rdev_{os.major(device.st_rdev)}_{os.minor(device.st_rdev)}.lock'
            self._lock = open(lock, 'a')
            try:
                fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                transport = serial.Serial(resolved, baud, timeout=0, write_timeout=.05, exclusive=True)
                if os.fstat(transport.fileno()).st_rdev != device.st_rdev:
                    raise ValueError('follower device identity changed during open')
            except Exception:
                if transport is not None:
                    transport.close()
                self._lock.close()
                raise
        self.transport = transport
        self.parser = StreamParser()
        self.seq = 0
        self.pending = {}
        self.targets = {}  # recent SET_TARGET transactions: NACK is still fatal
        self.completed = deque()
        self.last_request = float('-inf')
        self.closed = False

    def _send(self, cmd, payload=b'', control=False):
        if not self.verified and cmd != CMD_GET_STATUS:
            raise LinkError('wireless handshake incomplete; only read-only GET_STATUS allowed')
        if self.handshake_failed:
            raise LinkError('wireless handshake failed; close and reopen explicitly')
        now = self.clock()
        self.targets = {k: t for k, t in self.targets.items() if now - t < .5}
        for _ in range(256):
            seq = self.seq
            self.seq = (self.seq + 1) % 256
            if not any(k[0] == seq for k in (*self.pending, *self.targets)):
                break
        else:
            raise LinkError('sequence space exhausted')
        key = (seq, cmd)
        if control:
            self.pending[key] = now
        elif cmd == CMD_SET_TARGET:
            self.targets[key] = now
        frame = build_frame(cmd, seq, payload)
        if self.transport.write(frame) != len(frame):
            raise LinkError('partial serial write')
        return key

    def command(self, cmd, payload=b''):
        return self._send(cmd, payload, control=True)

    def target_ready(self):
        # Radio request/reply and target bursts must not share the same slot.
        # Never fake receipt freshness or catch up skipped target slots.
        return (not self.stagger_targets or
                self.clock() - self.last_request >= self.status_period * .5 - 1e-9)

    def set_target(self, q):
        if not finite7(q):
            raise ValueError('target requires seven finite angles')
        return self._send(CMD_SET_TARGET, b'\x00' + struct.pack('<7f', *q))

    def poll(self):
        now = self.clock()
        samples = []
        if not self.verified and (self.handshake_failed or now >= self.handshake_deadline):
            self.handshake_failed = True
            raise LinkError('wireless GET_STATUS handshake timeout; no controls allowed')
        data = self.transport.read(min(8192, max(1, self.transport.in_waiting)))
        for cmd, seq, payload in self.parser.feed(data):
            if cmd == RSP_STATUS:
                if not self.verified:
                    if self.handshake_request is None or seq != self.handshake_request[0]:
                        continue
                    try:
                        sample = parse_status(payload, self.clock())
                        if (sample.state not in (0, 1, 2, 3) or sample.stop_reason not in (0, 1, 2, 3, 4)
                                or sample.flags & ~0x0B or (sample.state != 3 and sample.stop_reason != 0)):
                            raise ValueError('invalid STATUS state/reason/flags')
                    except ValueError as exc:
                        self.handshake_failed = True
                        raise LinkError('wireless invalid handshake STATUS: ' + str(exc)) from exc
                    self.verified = True
                    samples.append(sample)  # MirrorCore still applies every health check.
                else:
                    samples.append(parse_status(payload, self.clock()))
            elif cmd in (RSP_ACK, RSP_NACK):
                if len(payload) != 2:
                    raise LinkError('malformed ACK/NACK')
                key = (seq, payload[0])
                if key not in self.pending and key not in self.targets:
                    continue  # unrelated/stale responses cannot complete transactions
                if key in self.pending and now - self.pending[key] >= .5:
                    del self.pending[key]
                    raise LinkError(f'control ACK timeout: {key}; no retry')
                if cmd == RSP_NACK or payload[1] != 0:
                    self.pending.pop(key, None)
                    self.targets.pop(key, None)
                    raise LinkError(f'NACK seq={seq} cmd={payload[0]} code={payload[1]}')
                if key in self.pending:
                    del self.pending[key]
                    self.completed.append(key)
                self.targets.pop(key, None)
        expired = [key for key, t in self.pending.items() if now - t >= .5]
        if expired:
            for key in expired:
                del self.pending[key]
            raise LinkError(f'control ACK timeout: {expired}; no retry')
        if now - self.last_request >= self.status_period - 1e-9:
            # Poll GET_STATUS at the status rate until verified, so a single lost
            # radio reply cannot permanently latch the handshake. No mutating
            # command (including ESTOP) is permitted before protocol identification.
            # Each re-probe uses a fresh seq, so a late reply to an older probe is ignored.
            key = self._send(CMD_GET_STATUS)  # GET_STATUS ACK is not identity proof
            if not self.verified:
                self.handshake_request = key
            self.last_request = now
        return samples

    def close(self):
        if not self.closed:
            self.closed = True
            try:
                self.transport.close()
            finally:
                if self._lock is not None:
                    self._lock.close()


class MockFollowerLink:
    """No hardware imports or device discovery. Simulated feedback follows targets."""
    def __init__(self, *, clock):
        self.clock = clock
        self.sample = FollowerSample((0.,) * 7, clock(), state=0)
        self.target = self.sample.position
        self.last = clock()
        self.completed = deque()
        self.commands = []
        self.closed = False

    def command(self, cmd, payload=b''):
        self.commands.append((cmd, payload))
        if cmd == CMD_ENABLE:
            self.sample = replace(self.sample, state=1)
        elif cmd == CMD_DISABLE:
            self.sample = replace(self.sample, state=0)
        elif cmd == CMD_ESTOP:
            self.sample = replace(self.sample, state=3, stop_reason=1)
            self.target = self.sample.position
        elif cmd == CMD_RESET_STOP:
            self.sample = replace(self.sample, state=0, stop_reason=0)
        key = (len(self.commands) % 256, cmd)
        self.completed.append(key)
        return key

    def set_target(self, q):
        if self.sample.state not in (1, 2):
            raise LinkError('mock target while disabled/stopped')
        self.target = tuple(q)
        self.sample = replace(self.sample, state=2)

    def poll(self):
        now = self.clock()
        if now <= self.last:
            return []
        dt, self.last = now - self.last, now
        step = .25 * dt
        q = tuple(a + max(-step, min(step, b - a)) for a, b in zip(self.sample.position, self.target))
        self.sample = replace(self.sample, position=q, received_at=now)
        return [self.sample]

    def close(self):
        self.closed = True
