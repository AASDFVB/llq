#!/usr/bin/env python3
"""Read-only C-board diagnostics: query 0x18 and print CAN drop counters.

Never enables, disables, moves or resets anything. Requires exclusive access to
the serial port (stop gravity_follow.py / gravity_console.py first).
"""
import argparse
import struct
import sys

import serial

from gravity_console import Link

CMD_GET_DIAG, RSP_INFO = 0x18, 0x84


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--count', type=int, default=1)
    args = parser.parse_args()
    if not 1 <= args.count <= 100:
        parser.error('--count must be 1..100')
    with serial.Serial(args.port, 115200, timeout=.05, write_timeout=.2, exclusive=True) as port:
        link = Link(port)
        for _ in range(args.count):
            payload = link.request(CMD_GET_DIAG, RSP_INFO)
            if len(payload) != 8:
                raise SystemExit(f'unexpected diag payload length: {len(payload)}')
            queued, sent = struct.unpack('<II', payload)
            print(f'board_queue_drops={queued} reference_send_drops={sent}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
