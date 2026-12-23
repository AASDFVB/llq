#!/usr/bin/env python3
"""Exclusive serial console: periodic queries, operator-confirmed home request."""
import argparse
import binascii
import math
import queue
import struct
import threading
import time


def frame(cmd, seq, payload=b''):
    body = bytes((cmd, seq, len(payload))) + payload
    return b'\xaa' + body + struct.pack('<H', binascii.crc_hqx(body, 65535))


class CommandRejected(ValueError):
    """A CRC-checked, sequence-matched NACK, not an ambiguous timeout."""

    def __init__(self, command, code):
        self.command = command
        self.code = code
        super().__init__(f'命令 {command:#x} 被拒绝: {code}')


class Link:
    def __init__(self, serial):
        self.serial = serial
        self.seq = 0
        self.buf = bytearray()
        self.stream = None       # latest unsolicited 0x8b frame
        self.stream_count = 0

    def _accept_stream(self, payload):
        """Decode the unsolicited status frame: calibrated, seen, follow, state, t_ms, six int16 mrad."""
        if len(payload) != 20:
            return
        calibrated, seen, follow, state = payload[0], payload[1], payload[2], payload[3]
        t_ms = int.from_bytes(payload[4:8], 'little')
        q = [int.from_bytes(payload[8 + 2 * i:10 + 2 * i], 'little', signed=True) / 1000.0
             for i in range(6)]
        self.stream = {'calibrated': calibrated, 'seen': seen, 'follow': follow,
                       'state': state, 't_ms': t_ms, 'q': q}
        self.stream_count += 1

    def request(self, cmd, response=None, payload=b''):
        self.seq = (self.seq + 1) % 256
        self.serial.write(frame(cmd, self.seq, payload))
        end = time.monotonic() + .15
        data = None
        ack = False
        while time.monotonic() < end:
            self.buf.extend(self.serial.read(128))
            while len(self.buf) >= 4:
                if self.buf[0] != 170 or self.buf[3] > 120:
                    del self.buf[0]
                    continue
                n = self.buf[3] + 6
                if len(self.buf) < n:
                    break
                f = bytes(self.buf[:n])
                del self.buf[:n]
                if binascii.crc_hqx(f[1:-2], 65535) != int.from_bytes(f[-2:], 'little'):
                    continue
                if f[1] == 0x8b:          # unsolicited stream: never a request reply
                    self._accept_stream(f[4:-2])
                    continue
                if f[2] != self.seq:
                    continue
                p = f[4:-2]
                if f[1] == 0x83 and len(p) == 2 and p[0] == cmd:
                    raise CommandRejected(cmd, p[1])
                if f[1] == 0x82 and p == bytes((cmd, 0)):
                    ack = True
                elif f[1] == response:
                    data = p
            if ack and (response is None or data is not None):
                return data
        raise TimeoutError(f'命令 {cmd:#x} 应答超时；不要重复发送运动命令')

    def write_only(self, cmd, payload=b''):
        """Queue a frame without waiting for its ACK/response."""
        self.seq = (self.seq + 1) % 256
        self.serial.write(frame(cmd, self.seq, payload))
        return self.seq

    def pump(self):
        """Drain and discard complete incoming frames without blocking.

        Used for target ACKs and late responses while the follow loop is
        running asynchronously. A CRC/sequence mismatch is ignored here;
        synchronous operator commands use request() and still validate it.
        """
        n = self.serial.in_waiting
        if n:
            self.buf.extend(self.serial.read(n))
        while len(self.buf) >= 4:
            if self.buf[0] != 170 or self.buf[3] > 120:
                del self.buf[0]
                continue
            size = self.buf[3] + 6
            if len(self.buf) < size:
                break
            f = bytes(self.buf[:size])
            del self.buf[:size]
            if binascii.crc_hqx(f[1:-2], 65535) != int.from_bytes(f[-2:], 'little'):
                continue
            if f[1] == 0x8b:
                self._accept_stream(f[4:-2])


def home_allowed(gravity, home):
    verified, active, attached, ramp, scale = gravity
    status, enabled, reason = home
    return (verified, active, attached, ramp, scale) == (1, 1, 0, 1., 0.) and (status, enabled, reason) == (0, 1, 0)


def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    args = parser.parse_args()
    commands = queue.Queue()

    def reader():
        try:
            while True:
                command = input().split('#', 1)[0].strip()
                if command:
                    commands.put(command)
        except EOFError:
            commands.put('quit')

    with serial.Serial(args.port, 115200, timeout=.01, write_timeout=.05, exclusive=True) as s:
        link = Link(s)
        print('查询保活已打开。回零请确认空载、路径无障碍、可靠支撑，再输入 home-confirm。退出前先确认已失能。', flush=True)
        threading.Thread(target=reader, daemon=True).start()
        last = None
        while True:
            start = time.monotonic()
            try:
                g = struct.unpack('<BBBff', link.request(0x0d, 0x86))
                h = struct.unpack('<BBB', link.request(0x10, 0x88))
                grip = struct.unpack('<BBB', link.request(0x12, 0x89))
                state = (*g[:3], round(g[3], 2), round(g[4], 2), *h, *grip)
                if state != last:
                    print('verified,active,payload,ramp,scale,home,enabled,reason,gripper,action,gripper_fault:', state, flush=True)
                    last = state
                try:
                    command = commands.get_nowait()
                except queue.Empty:
                    command = ''
                if command == 'home-confirm':
                    if home_allowed(g, h) and grip[0] in (0,3):
                        link.request(0x0f)
                        print('回零请求已接受；home=2 才表示到位。', flush=True)
                    else:
                        print('未发送：当前状态不允许回零。', flush=True)
                elif command in ('open-confirm','close-confirm') or command.startswith('grip-confirm '):
                    if not (g[:3]==(1,1,0) and g[3:]==(1.,0.) and h[0]!=1 and grip[0] in (0,3)):
                        print('未发送：夹爪动作条件不满足', flush=True)
                    else:
                        if command.startswith('grip-confirm '):
                            if len(command.split())!=2: raise ValueError('用法: grip-confirm XOUT')
                            x=float(command.split()[1])
                            if not math.isfinite(x): raise ValueError('目标必须有限')
                            payload=b'\x03'+struct.pack('<f',x)
                        else:
                            payload=bytes([1 if command=='open-confirm' else 2])
                        link.request(0x11,payload=payload)
                        print('夹爪请求已接受；gripper=3 表示目标到位保持，不代表实际抓牢。',flush=True)
                elif command in ('payload-on-confirm','payload-off-confirm'):
                    attach=command=='payload-on-confirm'
                    if g[:2]!=(1,1) or g[3]!=1. or h[0]==1 or (attach and grip[:2]!=(3,3)):
                        print('未发送：负载切换条件不满足',flush=True)
                    else:
                        link.request(0x0c,payload=bytes([attach]))
                elif command == 'quit':
                    if not g[1] and not h[1]:
                        return
                    print('仍使能；先支撑并现场失能，再退出。', flush=True)
                elif command:
                    print('支持 home-confirm / open-confirm / close-confirm / grip-confirm XOUT / payload-on-confirm / payload-off-confirm / quit', flush=True)
            except ValueError as e:
                print(e, flush=True)
            except (TimeoutError, serial.SerialException, struct.error) as e:
                print(f'通信异常: {e}；保活结束，看门狗仍有效，请确保支撑。', flush=True)
                return
            time.sleep(max(0., .2 - (time.monotonic() - start)))


if __name__ == '__main__':
    main()
