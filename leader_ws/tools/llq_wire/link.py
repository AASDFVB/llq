"""Read-only follower serial probe: GET_STATUS polling and STATUS decoding only.

No control commands, no target writes, no ESTOP: this seam exists for the
read-only probe (`tools/follower_readonly.py`) and the offline wire check.
Frames other than STATUS are parsed and discarded. The port must be explicit,
must resolve to a character device, must not be the leader's 2e88:4603 USB
device, and is locked exclusively by device identity (rdev), not by path.
"""
import math
import os
import stat

from .protocol import CMD_GET_STATUS, RSP_STATUS, StreamParser, parse_status


class LinkError(RuntimeError):
    pass


class SerialFollowerLink:
    def __init__(self, *, clock, port=None, baud=115200, transport=None, status_hz=20.):
        if not math.isfinite(status_hz) or not 0 < status_hz <= 20:
            raise ValueError('status_hz must be in (0, 20]')
        if type(baud) is not int or baud <= 0:
            raise ValueError('baud must be a positive integer')
        self.clock = clock
        self.status_period = 1. / status_hz
        self._lock = None
        if transport is None:
            if not port:
                raise ValueError('serial mode requires an explicit port')
            import fcntl
            import serial
            from serial.tools import list_ports
            resolved = os.path.realpath(port)
            device = os.stat(resolved)
            if not stat.S_ISCHR(device.st_mode):
                raise ValueError('port must resolve to a character device')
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
            lock = f'/tmp/llq_follower_rdev_{os.major(device.st_rdev)}_{os.minor(device.st_rdev)}.lock'
            self._lock = open(lock, 'a')
            try:
                fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                transport = serial.Serial(resolved, baud, timeout=0, write_timeout=.05, exclusive=True)
                if os.fstat(transport.fileno()).st_rdev != device.st_rdev:
                    raise ValueError('device identity changed during open')
            except Exception:
                if transport is not None:
                    transport.close()
                self._lock.close()
                raise
        self.transport = transport
        self.parser = StreamParser()
        self.seq = 0
        self.last_request = float('-inf')
        self.closed = False

    def poll(self):
        """Return newly received STATUS samples; poll GET_STATUS at status_hz."""
        now = self.clock()
        samples = []
        data = self.transport.read(min(8192, max(1, self.transport.in_waiting)))
        for cmd, _seq, payload in self.parser.feed(data):
            if cmd == RSP_STATUS:
                samples.append(parse_status(payload, self.clock()))
            # ACK/NACK/INFO frames are intentionally ignored: read-only probe.
        if now - self.last_request >= self.status_period - 1e-9:
            from .protocol import build_frame
            frame = build_frame(CMD_GET_STATUS, self.seq)
            self.seq = (self.seq + 1) % 256
            if self.transport.write(frame) != len(frame):
                raise LinkError('partial serial write')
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
