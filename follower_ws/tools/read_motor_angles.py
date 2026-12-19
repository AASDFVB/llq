#!/usr/bin/env python3
"""Read-only XOUT/P_M registers, never enables, sends MIT or writes registers."""
import argparse
import math
import sys
import time
from pathlib import Path

import yaml

# Run from source without needing this tools directory installed as a ROS package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/follower_gravity'))
from follower_gravity.can_transport import CanTransport


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path,
                        default=root / 'src/follower_gravity/config/follower.gravity.yaml')
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--hz', type=float, default=2.)
    parser.add_argument('--include-gripper', action='store_true',
                        help='Also query ID7 raw registers, without joint conversion')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 1800:
        parser.error('--seconds must be in (0, 1800]')
    if not math.isfinite(args.hz) or not 0 < args.hz <= 10:
        parser.error('--hz must be in (0, 10]')
    cfg = yaml.safe_load(args.profile.read_text())
    axes = [dict(a) for a in cfg['joints']]
    if args.include_gripper:
        # Transport needs ranges to validate its axis table; no codec/torque uses
        # these values here. Register floats are independent of MIT ranges.
        axes.append(dict(axes[-1], name='J6(raw only)', motor_id=7, feedback_id=23))
    print('REGISTER READ ONLY. No enable/disable, MIT, zero or register writes.')
    print('Stop the CAN controller/reader first; device lock conflicts are refused.')
    print('joint = XOUT/(direction*ratio)+offset; NO automatic turn correction.')
    print('J0 near ±pi may have a branch ambiguity; do not use this viewer to certify safety.')
    try:
        with CanTransport(cfg['device'], axes, .05) as bus:
            start = time.monotonic()
            while time.monotonic()-start < args.seconds:
                tick = time.monotonic()
                print('\n' + time.strftime('%H:%M:%S') +
                      '  axis/ID      XOUT(rad)       P_M(rad)       joint(rad)     joint(deg)', flush=True)
                for i, a in enumerate(axes):
                    try:
                        xout = bus.read_float(a['motor_id'], 0x51)
                        pm = bus.read_float(a['motor_id'], 0x50)
                        if i < 6:
                            q = xout/(a['direction']*a['ratio'])+a['offset']
                            converted = f'{q:+14.6f} {math.degrees(q):+14.3f}'
                        else:
                            converted = '    uncalibrated gripper'
                        print(f'{a["name"]}/{a["motor_id"]:<2} {xout:+14.6f} {pm:+14.6f} {converted}', flush=True)
                    except (TimeoutError, ValueError) as exc:
                        print(f'{a["name"]}/{a["motor_id"]}: NO VALID SAMPLE: {exc}', flush=True)
                time.sleep(max(0., 1/args.hz-(time.monotonic()-tick)))
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f'CAN read failed (no control action performed): {exc}\n')


if __name__ == '__main__':
    main()
