#!/usr/bin/env python3
"""Offline C firmware/Python wire compatibility; never opens a device."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from llq_wire.protocol import build_frame, StreamParser, parse_status

DRIVER = r'''
#include "follower.h"
#include <stdio.h>
static bool can_send(uint8_t b,uint16_t id,const uint8_t*d){(void)b;(void)id;(void)d;return true;}
static void clear(void){}
static bool serial_send(const uint8_t*d,uint16_t n){for(int i=0;i<n;i++)printf("%02x",d[i]);puts("");return true;}
int main(void){follower_t f;follower_io_t io={can_send,clear,serial_send,0};follower_init(&f,io,100);unsigned x;while(scanf("%2x",&x)==1)follower_receive(&f,(uint8_t)x,100);return 0;}
'''


def main():
    with tempfile.TemporaryDirectory(prefix='llq_wire_') as tmp:
        driver = Path(tmp)/'driver.c'
        exe = Path(tmp)/'driver'
        driver.write_text(DRIVER)
        app = ROOT/'follower_fw/app'
        # Mirror follower_fw/Makefile CORE: follower.c now depends on the
        # gravity/home/gripper/preflight modules, so link the whole app core.
        core = ['follower.c', 'config.c', 'serial_protocol.c', 'gravity_control.c',
                'gravity_model.c', 'gravity_home.c', 'gravity_gripper.c',
                'gravity_preflight.c', 'local_key.c', 'status_beacon.c']
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                        '-I'+str(app), str(driver)] +
                       [str(app/name) for name in core] +
                       ['-lm', '-o', str(exe)], check=True)
        requests = [build_frame(8, 37), build_frame(3, 38),
                    build_frame(1, 39, b'\x00'), build_frame(0x70, 40)]
        # Include noise and a corrupted CRC to ensure they do not emit replies.
        bad = bytearray(build_frame(8, 99)); bad[-1] ^= 1
        wire = b'\x00\x7f' + bytes(bad) + b''.join(requests)
        run = subprocess.run([str(exe)], input=wire.hex(), text=True,
                             capture_output=True, check=True)
        parser = StreamParser()
        frames = []
        for line in run.stdout.splitlines():
            frames.extend(parser.feed(bytes.fromhex(line)))
        assert [(c,s) for c,s,p in frames] == [(0x81,37),(0x82,37),(0x82,38),(0x83,39),(0x83,40)], frames
        sample = parse_status(frames[0][2], 1.0)
        assert sample.state == 0 and sample.flags & 1  # missing feedback never healthy
        assert len(sample.position) == 7
        assert frames[1][2] == bytes([8,0])
        assert frames[2][2] == bytes([3,0])
        assert frames[3][2] == bytes([1,1])
        assert frames[4][2] == bytes([0x70,3])
        print('PASS: real C parser/status/ACK/NACK <-> Python CRC16, seq echo, seven axes, corruption rejection; no hardware IO')


if __name__ == '__main__':
    main()
