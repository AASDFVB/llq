"""USB button module -> leader motion services (read-only device, service calls only).

Reads the module's keyboard interface (evdev, stdlib only) and calls the strict-mode
leader services on key press. It never enables hardware and never commands motion
directly: it only posts Trigger requests, and every reply is logged.

Default mapping (override with ROS parameters):
  KEY_1 -> /leader/record_point   record the current pose as A
  KEY_2 -> /leader/goto_point     move back to A
  KEY_3 -> /leader/cancel_point   cancel a queued/running motion
  KEY_4 -> /leader/home           move to the software zero (set home_key:=0 to disable)
"""
import os
import select
import struct
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

EVENT = struct.Struct('llHHi')  # struct input_event on 64-bit Linux
EV_KEY = 0x01
KEY_NAMES = {2: 'KEY_1', 3: 'KEY_2', 4: 'KEY_3', 5: 'KEY_4', 28: 'KEY_ENTER', 57: 'KEY_SPACE'}


class ButtonBridge(Node):
    def __init__(self):
        super().__init__('leader_button_bridge')
        self.declare_parameter('device', '/dev/input/by-id/usb-0483_5750-if01-event-kbd')
        self.declare_parameter('record_key', 2)
        self.declare_parameter('goto_key', 3)
        self.declare_parameter('cancel_key', 4)
        self.declare_parameter('home_key', 5)  # KEY_4; 0 disables the mapping
        self.declare_parameter('debounce_seconds', 0.3)
        self.declare_parameter('poll_seconds', 0.01)

        device = self.get_parameter('device').value
        self.debounce = float(self.get_parameter('debounce_seconds').value)
        self.mapping = {
            int(self.get_parameter('record_key').value): ('/leader/record_point', '记录 A'),
            int(self.get_parameter('goto_key').value): ('/leader/goto_point', '回到 A'),
            int(self.get_parameter('cancel_key').value): ('/leader/cancel_point', '取消运动'),
        }
        home_key = int(self.get_parameter('home_key').value)
        if home_key:
            self.mapping[home_key] = ('/leader/home', '回软件零点')

        self.fd = None
        self.device = device
        self.last_press = {}
        self.srv_clients = {}
        self._open_device()
        self.create_timer(float(self.get_parameter('poll_seconds').value), self._poll)

    def _open_device(self):
        try:
            self.fd = os.open(self.device, os.O_RDONLY | os.O_NONBLOCK)
            self.get_logger().info(f'已打开按键设备 {self.device}')
        except OSError as exc:
            self.fd = None
            self.get_logger().error(f'无法打开 {self.device}: {exc}（插入后本节点会自动重试）')

    def _client(self, name):
        if name not in self.srv_clients:
            self.srv_clients[name] = self.create_client(Trigger, name)
        return self.srv_clients[name]

    def _poll(self):
        if self.fd is None:
            self._open_device()
            return
        try:
            ready, _, _ = select.select([self.fd], [], [], 0)
        except (OSError, ValueError):
            os.close(self.fd)
            self.fd = None
            self.get_logger().error('按键设备已断开，等待重新连接')
            return
        if not ready:
            return
        try:
            data = os.read(self.fd, EVENT.size * 64)
        except BlockingIOError:
            return
        except OSError as exc:
            os.close(self.fd)
            self.fd = None
            self.get_logger().error(f'读取按键设备失败: {exc}')
            return
        for offset in range(0, len(data) - EVENT.size + 1, EVENT.size):
            _sec, _usec, ev_type, code, value = EVENT.unpack_from(data, offset)
            if ev_type != EV_KEY or value != 1:  # press edge only; ignore release/repeat
                continue
            self._on_press(code)

    def _on_press(self, code):
        name = KEY_NAMES.get(code, f'code{code}')
        target = self.mapping.get(code)
        if target is None:
            self.get_logger().info(f'{name} 未映射，忽略')
            return
        now = time.monotonic()
        if now - self.last_press.get(code, 0.0) < self.debounce:
            self.get_logger().warn(f'{name} 抖动/连按，已忽略')
            return
        self.last_press[code] = now
        service, label = target
        client = self._client(service)
        if not client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error(
                f'{name} → {label}：服务 {service} 不可用'
                '（需 enable_home:=true 启动且控制器 active）')
            return
        self.get_logger().info(f'{name} → {label}：请求 {service}')
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f, n=name, s=service, l=label: self._reply(f, n, s, l))

    def _reply(self, future, key_name, service, label):
        try:
            response = future.result()
        except Exception as exc:  # service call failed
            self.get_logger().error(f'{key_name} → {label}：{service} 调用失败: {exc}')
            return
        # rclpy loggers reject a stored severity callable; call the method directly.
        message = f'{key_name} → {label}：success={response.success}，{response.message}'
        if response.success:
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)


def main():
    # timeout/SIGTERM must unwind through the same clean shutdown path as Ctrl+C;
    # otherwise rclpy.spin() raises "context is not valid" during teardown.
    import signal

    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)
    rclpy.init()
    node = None
    try:
        node = ButtonBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.fd is not None:
                os.close(node.fd)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
