"""Static hardware boundary checks supplement callback execution (no device I/O)."""
from pathlib import Path
root = Path(__file__).resolve().parents[1]
board = (root / 'bsp/board.c').read_text()
conf = (root / 'bsp/usbd_conf.c').read_text()
desc = (root / 'bsp/usbd_desc.c').read_text()
# Historical USB hardware identity checks retained independently. Current sole
# control input/linked sources are checked by check_uart_wiring.py.
assert 'follower_receive(' not in board
assert 'GPIO_PIN_12|GPIO_PIN_11' in conf
assert 'GPIO_AF10_OTG_FS' in conf and 'GPIOB' not in conf
assert 'USB_OTG_FS' in conf and 'vbus_sensing_enable = DISABLE' in conf
assert 'USBD_VID     0xCAFE' in desc and 'USBD_PID_FS     0x4001' in desc
assert '"LLQ7Follower"' in desc
for index, offset in [(1, 2), (2, 18), (3, 34)]:
    assert f'IntToUnicode(*(const uint32_t *)DEVICE_ID{index}, &USBD_StringSerial[{offset}], 8)' in desc
print('Historical native FS pins/identity checks PASS (not current firmware input)')
