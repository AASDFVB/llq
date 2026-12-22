#!/usr/bin/env python3
"""Read-only evdev probe for the USB button module (stdlib only, no device writes).

Prints every input event with decoded names so the button -> key/button mapping can be
identified before wiring it to /leader/record_point or /leader/goto_point.
"""
import argparse
import os
import select
import struct
import sys
import time

EVENT = struct.Struct('llHHi')  # struct input_event on 64-bit Linux
EV_SYN, EV_KEY, EV_REL, EV_MSC = 0x00, 0x01, 0x02, 0x04
TYPE_NAMES = {EV_SYN: 'SYN', EV_KEY: 'KEY', EV_REL: 'REL', EV_MSC: 'MSC'}

KEY_NAMES = {
    1: 'KEY_ESC', 28: 'KEY_ENTER', 57: 'KEY_SPACE', 59: 'KEY_F1', 60: 'KEY_F2',
    61: 'KEY_F3', 62: 'KEY_F4', 63: 'KEY_F5', 64: 'KEY_F6', 65: 'KEY_F7',
    66: 'KEY_F8', 67: 'KEY_F9', 68: 'KEY_F10', 87: 'KEY_F11', 88: 'KEY_F12',
    103: 'KEY_UP', 105: 'KEY_LEFT', 106: 'KEY_RIGHT', 108: 'KEY_DOWN',
    272: 'BTN_LEFT', 273: 'BTN_RIGHT', 274: 'BTN_MIDDLE',
}
for i, ch in enumerate('ABCDEFGHIJKLMNOPQRSTUVWXYZ'):
    KEY_NAMES[30 + i] = f'KEY_{ch}'
for i in range(10):
    KEY_NAMES[2 + i] = f'KEY_{i + 1}'

REL_NAMES = {0: 'REL_X', 1: 'REL_Y', 2: 'REL_Z', 8: 'REL_WHEEL'}
MSC_NAMES = {4: 'MSC_SCAN'}


def device_name(path):
    try:
        real = os.path.realpath(path)
        node = os.path.basename(real)
        return open(f'/sys/class/input/{node}/device/name').read().strip()
    except OSError:
        return '?'


def describe(ev_type, code, value):
    tname = TYPE_NAMES.get(ev_type, f'TYPE{ev_type}')
    if ev_type == EV_KEY:
        name = KEY_NAMES.get(code, f'code{code}')
        state = {0: 'release', 1: 'press', 2: 'repeat'}.get(value, str(value))
        return f'{tname} {name} {state}'
    if ev_type == EV_REL:
        return f'{tname} {REL_NAMES.get(code, f"code{code}")} {value}'
    if ev_type == EV_MSC:
        return f'{tname} {MSC_NAMES.get(code, f"code{code}")} {value:#x}'
    if ev_type == EV_SYN:
        return f'{tname} code{code}'
    return f'{tname} code{code} value{value}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('devices', nargs='+', help='evdev paths, e.g. /dev/input/by-id/usb-0483_5750-if01-event-kbd')
    parser.add_argument('--seconds', type=float, default=30.)
    args = parser.parse_args()

    fds = {}
    for path in args.devices:
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        fds[fd] = path
        print(f'[{path}] {device_name(path)}', flush=True)

    deadline = time.monotonic() + args.seconds
    print(f'监听 {args.seconds:.0f} 秒，请依次按下各个按键…', flush=True)
    while time.monotonic() < deadline:
        ready, _, _ = select.select(list(fds), [], [], 0.2)
        for fd in ready:
            try:
                data = os.read(fd, EVENT.size * 64)
            except BlockingIOError:
                continue
            for offset in range(0, len(data) - EVENT.size + 1, EVENT.size):
                sec, usec, ev_type, code, value = EVENT.unpack_from(data, offset)
                if ev_type == EV_SYN:
                    continue
                stamp = time.strftime('%H:%M:%S', time.localtime(sec))
                print(f'{stamp}.{usec // 1000:03d}  {os.path.basename(fds[fd]):8s}  '
                      f'{describe(ev_type, code, value)}', flush=True)
    for fd in fds:
        os.close(fd)
    return 0


if __name__ == '__main__':
    sys.exit(main())
