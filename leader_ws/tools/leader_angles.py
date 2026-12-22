#!/usr/bin/env python3
"""Six-axis leader angle viewer. Requires disabled motors; no FC/FD/FE/FB.
Actively polls using nominal zero MIT (quantized), not passive CAN capture.
Never writes calibration/configuration. Stop ROS leader before use.
"""
import argparse
import fcntl
import math
import os
from pathlib import Path
import struct
import time

import serial
from serial.tools import list_ports
import yaml
from capture_zero import crc8

ROOT = Path(__file__).resolve().parents[1]


def probe(motor_id):
    frame = bytearray(b'\x55\xaa\x1e\x03')
    frame += struct.pack('<II', 1, 10) + b'\x00' + struct.pack('<I', motor_id)
    frame += bytes([0, 8, 0, 0]) + bytes.fromhex('8000800000000800') + b'\x00'
    frame[-1] = crc8(frame)
    return bytes(frame)


def decode(frame, joints):
    if len(frame) != 16 or frame[:2] != b'\xaa\x11' or frame[-1] != 0x55:
        return None
    can_id = struct.unpack_from('<I', frame, 3)[0]
    d = frame[7:15]
    for i, j in enumerate(joints):
        if can_id == j['feedback_id'] and (d[0] & 15) == j['motor_id']:
            q = ((d[1] << 8) | d[2]) / 65535 * (2*j['p_max']) - j['p_max']
            joint_q = j['direction'] * j['scale'] * q + j['offset']
            return i, q, joint_q, d[0] >> 4
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config', type=Path, default=ROOT/'config/leader.bounds628.yaml')
    ap.add_argument('--seconds', type=float, default=30, help='Duration 1..3600 seconds')
    ap.add_argument('--authorize-zero-mit', action='store_true', help='Confirm supported arm, disabled motors and zero MIT polling')
    args = ap.parse_args()
    if not args.authorize_zero_mit:
        ap.error('Confirm motors disabled, then pass --authorize-zero-mit')
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 3600:
        ap.error('--seconds must be 1..3600')
    joints = yaml.safe_load(args.config.read_text())['joints']
    if len(joints) != 6:
        ap.error('Require six configured joints')
    ports = [p for p in list_ports.comports() if (p.vid, p.pid) == (0x2e88, 0x4603)]
    if len(ports) != 1:
        ap.error('Require exactly one Damiao adapter VID:PID 2e88:4603')
    port = ports[0].device
    st = os.stat(port)
    key = f'serial:{os.major(st.st_rdev)}:{os.minor(st.st_rdev)}'
    h = 14695981039346656037
    for b in key.encode():
        h = ((h ^ b)*1099511628211) & ((1 << 64)-1)
    with open(f'/tmp/dual_arm_leader_{h:016x}.lock', 'a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            ap.error('Leader adapter occupied: stop ROS leader first')
        with serial.Serial(port, 2000000, timeout=.01, write_timeout=.1, exclusive=True) as s:
            fcntl.ioctl(s.fileno(), 0x540c)  # TIOCEXCL, same as hardware driver
            if s.write(bytes([0x55, 5, 0, 0xaa, 0x55])) != 5:
                raise RuntimeError('Adapter setup partial write')
            time.sleep(.2)
            s.reset_input_buffer()
            print(f'Port {port}; profile {args.config}; no enable/disable/internal-zero commands', flush=True)
            samples = [None]*len(joints)
            buf = bytearray()
            start = time.monotonic()
            due = start
            display = start
            index = 0
            while time.monotonic()-start < args.seconds:
                now = time.monotonic()
                if now >= due:
                    frame = probe(joints[index]['motor_id'])
                    if s.write(frame) != len(frame):
                        raise RuntimeError('Probe partial write; abort')
                    index = (index+1) % len(joints)
                    due = now + .05  # paced, one motor every 50ms
                buf.extend(s.read(2048))
                while len(buf) >= 16:
                    if buf[:2] != b'\xaa\x11' or buf[15] != 0x55:
                        del buf[0]
                        continue
                    result = decode(bytes(buf[:16]), joints)
                    del buf[:16]
                    if result is None:
                        continue
                    i, raw_q, joint_q, error = result
                    if error != 0:
                        raise RuntimeError(f'{joints[i]["name"]} ERR={error}: not disabled/healthy; abort further probes (no FD sent)')
                    samples[i] = (raw_q, joint_q, time.monotonic())
                now = time.monotonic()
                if now >= display:
                    print(f'\nElapsed {now-start:.1f}s  motor_rad   joint_rad   joint_deg   feedback', flush=True)
                    for j, sample in zip(joints, samples):
                        label = f'{j["name"]} ID{j["motor_id"]}'
                        if sample is None:
                            print(f'{label:16s}  --          --          --       NO_FEEDBACK')
                        else:
                            raw_q, q, received = sample
                            age = now-received
                            state = 'ERR0' if age <= .8 else 'STALE'
                            print(f'{label:16s} {raw_q:+10.6f} {q:+11.6f} {math.degrees(q):+10.3f}  {state} age={age:.3f}s')
                    display = now+.5
            missing = [j['name'] for j, sample in zip(joints, samples) if sample is None or time.monotonic()-sample[2] > .8]
            if missing:
                raise SystemExit('Missing/stale feedback: '+', '.join(missing))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nStopped; port closed. No enable/disable/zero command sent.')
