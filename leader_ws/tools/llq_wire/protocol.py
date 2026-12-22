"""Follower wire protocol; compatible CRC16-CCITT-FALSE frames, no I/O."""
import struct

SOF, MAX_PAYLOAD = 0xAA, 120
CMD_SET_TARGET, CMD_ENABLE, CMD_DISABLE = 1, 2, 3
CMD_ESTOP, CMD_RESET_STOP, CMD_GET_STATUS = 6, 7, 8
RSP_STATUS, RSP_ACK, RSP_NACK = 0x81, 0x82, 0x83


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd, seq, payload=b''):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('payload too long')
    body = bytes((cmd, seq, len(payload))) + payload
    return bytes((SOF,)) + body + struct.pack('<H', crc16(body))


class StreamParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            if self.buffer[0] != SOF:
                del self.buffer[0]
                continue
            if len(self.buffer) < 4:
                break
            length = self.buffer[3]
            if length > MAX_PAYLOAD:
                del self.buffer[0]
                continue
            total = length + 6
            if len(self.buffer) < total:
                break
            frame = self.buffer[:total]
            if crc16(frame[1:-2]) != int.from_bytes(frame[-2:], 'little'):
                del self.buffer[0]
                continue
            del self.buffer[:total]
            frames.append((frame[1], frame[2], bytes(frame[4:-2])))
        return frames


def parse_status(payload, received_at):
    from .sample import FollowerSample
    if len(payload) != 66:
        raise ValueError('STATUS must contain exactly 66 bytes')
    joints = [struct.unpack_from('<ihhb', payload, 3 + i * 9) for i in range(7)]
    return FollowerSample(tuple(x[0] * 1e-6 for x in joints), received_at,
                          payload[0], payload[1], payload[2],
                          tuple(x[1] * .01 for x in joints),
                          tuple(float(x[3]) for x in joints))
