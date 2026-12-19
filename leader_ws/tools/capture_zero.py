#!/usr/bin/env python3
"""Explicitly authorized bounded zero-MIT capture. Never FC/FD/FE/FB.
Writes evidence only; no automatic commissioning or configuration overwrite.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import statistics
import struct
import time
import serial
from serial.tools import list_ports
import yaml


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = (c >> 1) ^ 0x8c if c & 1 else c >> 1
    return c


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--authorize-zero-mit', action='store_true')
    ap.add_argument('--config', type=Path, help='Explicit current leader configuration')
    ap.add_argument('--joint', help='Capture only this joint, e.g. j3_joint')
    args = ap.parse_args()
    if not args.authorize_zero_mit: ap.error('explicit authorization required')
    root = Path(__file__).resolve().parents[1]
    cfg_path = args.config or root/'src/dual_arm_bringup/config/hardware.uncommissioned.yaml'
    cfg = yaml.safe_load(cfg_path.read_text())
    if args.joint:
        cfg['joints'] = [j for j in cfg['joints'] if j['name'] == args.joint]
        if len(cfg['joints']) != 1: ap.error('joint must match exactly one configured joint')
    ports = [p for p in list_ports.comports() if (p.vid, p.pid) == (0x2e88, 0x4603)]
    if len(ports) != 1: raise RuntimeError('require exactly one identified Damiao adapter')
    port = ports[0]; st = os.stat(port.device)
    key = f'serial:{os.major(st.st_rdev)}:{os.minor(st.st_rdev)}'
    h = 14695981039346656037
    for b in key.encode(): h = ((h ^ b)*1099511628211) & ((1 << 64)-1)
    records = [[] for _ in cfg['joints']]; buf = bytearray(); sent = 0
    lock = open(f'/tmp/dual_arm_leader_{h:016x}.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    s = None; failure = None
    try:
        s = serial.Serial(port.device, 2000000, timeout=.01, write_timeout=.1, exclusive=True)
        fcntl.ioctl(s.fileno(), 0x540c)
        assert s.write(bytes([0x55,5,0,0xaa,0x55])) == 5
        time.sleep(.2); s.reset_input_buffer()
        # Exact nominal zero command from llq codec; MIT quantization is not mathematical zero.
        data = bytes.fromhex('8000800000000800')
        for cycle in range(20):
            for j in cfg['joints']:
                frame = bytearray(b'\x55\xaa\x1e\x03')
                frame += struct.pack('<II',1,10) + b'\x00' + struct.pack('<I',j['motor_id'])
                frame += bytes([0,8,0,0]) + data + b'\x00'
                frame[-1] = crc8(frame)
                assert len(frame) == 30
                if s.write(frame) != 30: raise RuntimeError('partial write')
                sent += 1
            deadline = time.monotonic()+.1
            while time.monotonic() < deadline:
                buf.extend(s.read(2048))
                while len(buf) >= 16:
                    if buf[0] != 0xaa or buf[1] != 0x11 or buf[15] != 0x55:
                        del buf[0]; continue
                    f = bytes(buf[:16]); del buf[:16]
                    can = struct.unpack_from('<I',f,3)[0]; d = f[7:15]
                    for i,j in enumerate(cfg['joints']):
                        if can != j['feedback_id'] or (d[0]&15) != j['motor_id']: continue
                        error = d[0] >> 4
                        if error != 0: raise RuntimeError(f'{j["name"]} error={error}: require disabled ERR0, abort further TX')
                        code = (d[1]<<8)|d[2]
                        q = code/65535*(2*j['p_max'])-j['p_max']
                        records[i].append({'code':code,'q_motor':q,'error':error})
    except Exception as exc:
        failure = str(exc)
    finally:
        if s is not None: s.close()
        lock.close()
    axes = []
    for j, rows in zip(cfg['joints'],records):
        qs = [r['q_motor'] for r in rows]
        median = statistics.median(qs) if qs else None
        span = max(qs)-min(qs) if qs else None
        axes.append(dict(name=j['name'],samples=len(qs),q_motor_median=median,span_rad=span,
                         proposed_offset=-j['direction']*j['scale']*median if qs else None))
    good = failure is None and all(a['samples'] >= 15 and a['span_rad'] <= .003 for a in axes)
    report = dict(passed=good,error=failure,device=port.device,serial=port.serial_number,
                  can_tx_frames=sent,special_commands_sent=False,
                  ranges_verified=False,range_source=str(cfg_path)+'; position assumes configured P_MAX',axes=axes,raw=records)
    out = root/'reports'/('zero_capture_'+time.strftime('%Y%m%d_%H%M%S')+'.json')
    out.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='raw'},indent=2));print('Evidence:',out)
    if not good: raise SystemExit(1)


if __name__ == '__main__': main()
