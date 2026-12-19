#!/usr/bin/env python3
"""Explicit ST-LINK read-only RAM/CAN snapshot. Never halt/reset/write/flash."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]


def decode_uart(values):
    """Decode fixed uint32 v1 ABI; reject partial/unknown layouts explicitly."""
    if len(values) != 41 or any(v is None for v in values):
        return {'valid_layout': False, 'note': 'Incomplete or unknown UART ABI size'}
    if values[:2] != [1, 164]:
        return {'valid_layout': False, 'version': values[0], 'size_bytes': values[1]}
    names = 'rx_total tx_total pe fe ne ore rx_full tx_full tx_stall fault_count'.split()
    first_names = 'magic version source reason time_ms sr sr_valid rx_occupancy tx_occupancy progress_ms'.split()
    first = dict(zip(first_names, values[2:12]))
    first['counts'] = dict(zip(names, values[12:22]))
    parser_names = 'crc_good crc_bad parser_overflow parser_service_ms'.split()
    first.update(zip(parser_names, values[22:26]))
    labels = ['none', 'parity', 'framing', 'noise', 'overrun', 'rx_full', 'tx_full', 'tx_stall']
    first['reason_label'] = labels[first['reason']] if first['reason'] < len(labels) else 'unknown'
    committed = first['magic'] == 0x55415246 and first['version'] == 1
    return dict(valid_layout=True, first_committed=committed, first=first,
                counts=dict(zip(names, values[26:36])),
                parser=dict(zip(parser_names + ['latest_error_sr'], values[36:41])),
                note='Parser fields are main-service snapshots, not IRQ-time parser values. TX total means bytes handed to peripheral, not peer acknowledgement. Uncommitted first fields are not fault evidence.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--read-stlink', action='store_true',
                        help='Explicitly connect to the attached ST-LINK and read live RAM/registers')
    args = parser.parse_args()
    elf = ROOT/'follower_fw/build/follower.elf'
    text = subprocess.check_output(['arm-none-eabi-nm', '-S', str(elf)], text=True)
    symbols = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] in ('can_diagnostics', 'uart_diagnostics', 'app', 'uwTick'):
            symbols[parts[3]] = (int(parts[0],16), int(parts[1],16))
    commands = ['init', 'targets']
    for address, size in symbols.values():
        commands.append(f'mdw 0x{address:x} {(size+3)//4}')
    commands += ['mdw 0x40006400 8', 'mdw 0x40006800 8', 'shutdown']
    cmd = ['openocd', '-f', 'interface/stlink.cfg', '-f', 'target/stm32f4x.cfg',
           '-c', 'adapter speed 1000']
    for c in commands:
        cmd += ['-c', c]
    print('ELF:', elf)
    print('SYMBOLS:', symbols)
    if not args.read_stlink:
        print('Dry run only. Add --read-stlink to read live hardware. No halt/reset/flash command exists.')
        return
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    output = result.stdout + result.stderr
    words = {}
    for match in re.finditer(r'^0x([0-9a-fA-F]+):((?:\s+[0-9a-fA-F]{8})+)', output, re.M):
        base = int(match[1],16)
        for i, value in enumerate(match[2].split()):
            words[hex(base+4*i)] = int(value,16)
    decoded = None
    if 'can_diagnostics' in symbols:
        address, size = symbols['can_diagnostics']
        values = [words.get(hex(address+4*i)) for i in range(size//4)]
        if len(values) >= 32 and all(v is not None for v in values[:32]):
            fields = 'magic version source reason bus mailbox tsr esr age_ms time_ms seen_mask enabled_mask active_mask queued_mask'.split()
            bus_fields = 'tsr esr rf0r alst retries txok faults cancelled reason'.split()
            decoded = {'first': dict(zip(fields, values[:14])),
                       'bus': [dict(zip(bus_fields, values[14+9*i:23+9*i])) for i in range(2)]}
            reasons = ['none', 'transmit_error', 'unknown_completion', 'frame_age',
                       'arbitration_retry_limit', 'submit_failed', 'queue_full',
                       'bus_off', 'rx_overrun', 'rx_read_failed']
            code = decoded['first']['reason']
            decoded['first']['reason_label'] = reasons[code] if code < len(reasons) else 'unknown_version_or_reason'
            decoded['first_committed'] = values[0] == 0x43414e46 and values[1] == 1
            if not decoded['first_committed']:
                decoded['note'] = 'No committed v1 first fault; zero/partial fields are not evidence of a fault.'
    uart_decoded = None
    if 'uart_diagnostics' in symbols:
        address, size = symbols['uart_diagnostics']
        uart_decoded = decode_uart([words.get(hex(address+4*i)) for i in range(size//4)])
    report = dict(scope='read_only_no_halt_reset_write', elf=str(elf), symbols=symbols,
                  can_diagnostics=decoded, uart_diagnostics=uart_decoded,
                  returncode=result.returncode, words=words, raw=output,
                  warning='Symbol offsets require the attached board to run this exact ELF; reads are live, not atomic.')
    directory = ROOT/'reports'
    directory.mkdir(exist_ok=True)
    path = directory/('follower_stlink_'+time.strftime('%Y%m%d_%H%M%S')+'.json')
    path.write_text(json.dumps(report,indent=2)+'\n')
    print(output)
    if decoded is not None:
        print('CAN_DIAGNOSTICS:', json.dumps(decoded, indent=2))
    if uart_decoded is not None:
        print('UART_DIAGNOSTICS:', json.dumps(uart_decoded, indent=2))
    print('REPORT:',path)
    if result.returncode:
        raise SystemExit(result.returncode)
    if not words:
        raise SystemExit('No memory words read; inspect OpenOCD output')


if __name__ == '__main__':
    main()
