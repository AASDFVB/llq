"""Synchronous, exclusive SocketCAN transport. Construction never enables a motor.

``bus=`` accepts an offline object with send(message), recv(timeout) and
shutdown(); messages expose the usual python-can attributes. No worker threads.
Axis mappings require motor_id, feedback_id, p_max, v_max and t_max.
"""
from dataclasses import dataclass
import fcntl
import math
import os
import select
import socket
import struct
import time


def _limit(axis, key):
    value = float(axis[key])
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f'{key} must be finite and positive')
    return value


def _quantize(value, low, high, bits):
    value = float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'MIT value {value} outside [{low}, {high}]')
    return round((value - low) / (high - low) * ((1 << bits) - 1))


def pack_mit(position, velocity, kp, kd, tau, axis):
    """Encode without saturation: invalid/nonfinite commands raise ValueError."""
    p, v, t = (_limit(axis, key) for key in ('p_max', 'v_max', 't_max'))
    a = _quantize(position, -p, p, 16)
    b = _quantize(velocity, -v, v, 12)
    c = _quantize(kp, 0, 500, 12)
    d = _quantize(kd, 0, 5, 12)
    e = _quantize(tau, -t, t, 12)
    return bytes((a >> 8, a & 255, b >> 4, ((b & 15) << 4) | (c >> 8),
                  c & 255, d >> 4, ((d & 15) << 4) | (e >> 8), e & 255))


def decode(payload8, axis):
    """Decode MIT feedback; the caller must validate frame identity/type first."""
    b = bytes(payload8)
    if len(b) != 8:
        raise ValueError('Expected DLC8 MIT response')
    p, v, t = (_limit(axis, key) for key in ('p_max', 'v_max', 't_max'))
    def scalar(value, maximum, bits):
        return value / ((1 << bits) - 1) * 2 * maximum - maximum
    return dict(raw_position=scalar((b[1] << 8) | b[2], p, 16),
                velocity=scalar((b[3] << 4) | (b[4] >> 4), v, 12),
                torque=scalar(((b[4] & 15) << 8) | b[5], t, 12),
                error=b[0] >> 4,
                temperature=max(x if x < 128 else x - 256 for x in b[6:]))


@dataclass
class _Frame:
    arbitration_id: int
    data: bytes
    is_extended_id: bool = False
    is_remote_frame: bool = False
    is_error_frame: bool = False
    is_fd: bool = False

    @property
    def dlc(self):
        return len(self.data)


class _SocketBus:
    def __init__(self, device, timeout):
        self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.socket.settimeout(timeout)
            self.socket.bind((device,))
        except BaseException:
            self.socket.close()
            raise

    def send(self, message):
        data = struct.pack('=IB3x8s', message.arbitration_id, 8, message.data)
        if self.socket.send(data) != len(data):
            raise OSError('Short SocketCAN write')

    def recv(self, timeout):
        if not select.select([self.socket], [], [], timeout)[0]:
            return None
        data = self.socket.recv(72)
        if len(data) != 16:
            return _Frame(0, b'', is_fd=True)
        can_id, dlc, payload = struct.unpack('=IB3x8s', data)
        if dlc != 8:
            return _Frame(0, b'')
        frame = _Frame(can_id & 0x1FFFFFFF, payload[:dlc],
                       bool(can_id & 0x80000000), bool(can_id & 0x40000000),
                       bool(can_id & 0x20000000))
        return frame

    def shutdown(self):
        self.socket.close()


def _lock_paths(device):
    """Match device_identity.hpp + protocol.hpp, including unsigned FNV-1a."""
    ifindex = socket.if_nametoindex(device)
    ns = os.stat('/proc/self/ns/net')
    identity = f'socketcan:{ns.st_dev}:{ns.st_ino}:{ifindex}'
    hashed = 14695981039346656037
    for byte in identity.encode('ascii'):
        hashed = ((hashed ^ byte) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return (f'/tmp/dual_arm_leader_{hashed:016x}.lock',
            f'/tmp/follower_socketcan_{ns.st_dev}_{ns.st_ino}_{ifindex}.lock')


class CanTransport:
    def __init__(self, device, axes, timeout, *, bus=None):
        self.axes = tuple(dict(axis) for axis in axes)
        self.timeout = float(timeout)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('timeout must be finite and positive')
        if len(self.axes) not in (6, 7):
            raise ValueError('Expected ordered J0..J5 or J0..J6 axes')
        for i, axis in enumerate(self.axes):
            if axis['motor_id'] != i + 1:
                raise ValueError('Expected ordered motor IDs 1..6 (optionally 7)')
            if (type(axis['feedback_id']) is not int or
                    not 0 <= axis['feedback_id'] <= 0x7FF):
                raise ValueError('Feedback IDs must be standard CAN IDs')
            for key in ('p_max', 'v_max', 't_max'):
                _limit(axis, key)
        if len({a['feedback_id'] for a in self.axes}) != len(self.axes):
            raise ValueError('Duplicate feedback ID')
        self._locks = []
        self._pending = {}
        self._bus = None
        self._closed = False
        try:
            if bus is None:
                for path in _lock_paths(device):
                    fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
                    self._locks.append(fd)
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self._bus = _SocketBus(device, self.timeout)
            else:
                self._bus = bus
        except BaseException:
            self.close()
            raise

    def _check_open(self):
        if self._closed:
            raise RuntimeError('CAN transport is closed')

    def _send(self, can_id, payload):
        self._check_open()
        self._bus.send(_Frame(can_id, bytes(payload)))

    def send(self, axis_index, payload8):
        """MIT/special bytes are confined to the six arm axes, never J6."""
        if type(axis_index) is not int or not 0 <= axis_index < 6:
            raise ValueError('MIT output is restricted to J0..J5')
        payload = bytes(payload8)
        if len(payload) != 8:
            raise ValueError('Exactly 8 bytes required')
        self._send(self.axes[axis_index]['motor_id'], payload)

    def special(self, code, indices=range(6)):
        if code not in (0xFC, 0xFD):
            raise ValueError('Only enable FC and disable FD are supported')
        indices = tuple(indices)
        for i in indices:
            if type(i) is not int or not 0 <= i < len(self.axes) or (i == 6 and code != 0xFD):
                raise ValueError('J6 permits explicit FD disable only')
        for i in indices:
            self._send(self.axes[i]['motor_id'], b'\xff' * 7 + bytes([code]))

    def gripper_send(self, payload8):
        """Explicit gripper path, separate from arm-only send()."""
        if len(self.axes) != 7 or len(payload8) != 8:
            raise ValueError('Explicit seven-axis configuration required')
        self._send(7, payload8)

    def gripper_enable(self):
        if len(self.axes) != 7:
            raise ValueError('Explicit seven-axis configuration required')
        self._send(7, b'\xff'*7+b'\xfc')

    @staticmethod
    def _standard(frame):
        return (frame is not None and not any(getattr(frame, key, False) for key in
                ('is_extended_id', 'is_remote_frame', 'is_error_frame', 'is_fd'))
                and 0 <= frame.arbitration_id <= 0x7FF
                and frame.dlc == 8 and len(frame.data) == 8)

    def _accept(self, frame, register_phase=False):
        if not self._standard(frame):
            return
        # MIT position low byte occupies the opcode position too. Reject
        # register opcodes only while synchronously querying/draining registers;
        # outside that phase every valid MIT position code must remain usable.
        if register_phase and frame.data[2] in (0x33, 0xCC):
            return
        for i, axis in enumerate(self.axes):
            if frame.arbitration_id == axis['feedback_id'] and frame.data[0] & 15 == axis['motor_id']:
                sample = decode(frame.data, axis)
                sample['stamp'] = time.monotonic()
                self._pending[i] = sample
                break

    def poll(self):
        """Nonblocking bounded drain; returns only newly received samples."""
        self._check_open()
        for _ in range(256):
            frame = self._bus.recv(0.0)
            if frame is None:
                break
            self._accept(frame)
        result, self._pending = self._pending, {}
        return result

    def read_register(self, mid, rid):
        """Read one uint32 register, matching CAN ID, motor ID, opcode and RID.

        At most 50 ms; unrelated MIT frames remain available to poll().
        Raises TimeoutError and never writes registers.
        """
        if type(mid) is not int or mid not in [a['motor_id'] for a in self.axes]:
            raise ValueError('Unknown motor ID')
        if type(rid) is not int or not 0 <= rid <= 255:
            raise ValueError('RID must be uint8')
        self._check_open()
        # Drain queued responses before sending, avoiding stale register matches.
        for _ in range(256):
            frame = self._bus.recv(0.0)
            if frame is None:
                break
            self._accept(frame, register_phase=True)
        axis = self.axes[mid - 1]
        deadline = time.monotonic() + min(self.timeout, 0.05)
        self._send(0x7FF, bytes((mid, 0, 0x33, rid, 0, 0, 0, 0)))
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f'Motor {mid} register {rid:#x} timed out')
            frame = self._bus.recv(remaining)
            if frame is None:
                raise TimeoutError(f'Motor {mid} register {rid:#x} timed out')
            if (self._standard(frame) and frame.arbitration_id == axis['feedback_id']
                    and frame.data[0] & 15 == mid and frame.data[2] == 0x33
                    and frame.data[3] == rid):
                return struct.unpack('<I', bytes(frame.data[4:8]))[0]
            self._accept(frame, register_phase=True)

    def read_float(self, mid, rid):
        value = struct.unpack('<f', struct.pack('<I', self.read_register(mid, rid)))[0]
        if not math.isfinite(value):
            raise ValueError('Nonfinite register value')
        return value

    def close(self):
        """Release bus and locks, without sending any motor command."""
        if self._closed:
            return
        self._closed = True
        try:
            if self._bus is not None:
                self._bus.shutdown()
        finally:
            for fd in reversed(self._locks):
                os.close(fd)
            self._locks.clear()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
