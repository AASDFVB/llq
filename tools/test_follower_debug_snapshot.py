#!/usr/bin/env python3
"""Offline UART RAM ABI decoder regression. No device/network access."""
from follower_debug_snapshot import decode_uart

v = [0]*41
v[:2] = [1,164]
v[2:12] = [0x55415246,1,2,4,1234,8,1,17,28,1200]
v[12:22] = list(range(10))
v[22:26] = [10,11,12,1240]
v[26:36] = list(range(100,110))
v[36:41] = [20,21,22,1300,8]
d = decode_uart(v)
assert d['valid_layout'] and d['first_committed']
assert d['first']['reason_label']=='overrun' and d['first']['time_ms']==1234
assert d['first']['counts']['fault_count']==9 and d['counts']['fault_count']==109
assert d['first']['crc_good']==10 and d['parser']['latest_error_sr']==8
v[2]=0
assert not decode_uart(v)['first_committed']
v[0]=2
assert not decode_uart(v)['valid_layout']
assert not decode_uart(v[:-1])['valid_layout']
v[0]=1;v[5]=99
assert decode_uart(v)['first']['reason_label']=='unknown'
v[30]=None
assert not decode_uart(v)['valid_layout']
print('UART v1 decoder committed/uncommitted/unknown/partial/count offsets PASS; offline only')
