#!/usr/bin/env python3
"""Explicit-port GET_STATUS-only probe. Never sends enable, target, reset or ESTOP."""
import argparse
import json
from pathlib import Path
import statistics
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/dual_arm_teleop'))
from dual_arm_teleop.link import SerialFollowerLink


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--transport', choices=['usb_cdc', 'wireless_uart'], default='usb_cdc')
    parser.add_argument('--seconds', type=float, default=5.)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 30:
        parser.error('--seconds must be 1..30')
    samples, raw = [], bytearray()
    link = SerialFollowerLink(clock=time.monotonic, port=args.port,
                              follower_transport=args.transport, status_hz=5., handshake_timeout=3.)
    original_read = link.transport.read
    def read(n):
        data = original_read(n)
        raw.extend(data)
        return data
    link.transport.read = read
    error = None
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            for s in link.poll():
                samples.append(dict(time=time.monotonic()-start, state=s.state,
                                    reason=s.stop_reason, flags=s.flags, position=s.position,
                                    velocity=s.velocity, temperature=s.temperature))
            time.sleep(.01)
    except Exception as exc:
        error = str(exc)
    finally:
        link.close()  # close only: intentionally no ESTOP or other control command
    report = dict(mode='GET_STATUS_ONLY', port=args.port, transport=args.transport,
                  error=error, sample_count=len(samples), raw_rx_bytes=len(raw), samples=samples)
    if samples:
        report['median_q'] = [statistics.median(s['position'][i] for s in samples) for i in range(7)]
        report['span_q'] = [max(s['position'][i] for s in samples)-min(s['position'][i] for s in samples) for i in range(7)]
        report['all_feedback_healthy'] = all(not(s['flags'] & 3) for s in samples)
        report['all_disabled'] = all(s['state'] == 0 for s in samples)
    directory = ROOT/'reports'
    directory.mkdir(exist_ok=True)
    destination = directory/('follower_readonly_'+time.strftime('%Y%m%d_%H%M%S')+'.json')
    destination.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k != 'samples'}, indent=2))
    if samples:
        print('LAST:', json.dumps(samples[-1]))
    print('REPORT:', destination)
    return 0 if samples and error is None else 1


if __name__ == '__main__':
    sys.exit(main())
