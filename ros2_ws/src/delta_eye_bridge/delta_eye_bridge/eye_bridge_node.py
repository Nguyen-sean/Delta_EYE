#!/usr/bin/env python3
"""Cầu nối ROS 2 <-> master ESP32 của Delta Eyes (firmware v1).

Topic vào:
  /eye/gaze  geometry_msgs/Vector3   x = az (độ, 0-360), y = tilt (độ), z = twist (độ)
  /eye/cmd   std_msgs/String         lệnh thô cho master (chỉ các lệnh trong whitelist)
Topic ra:
  /eye/ready   std_msgs/Bool     true khi đủ 3 node online + đã home + không lỗi
  /eye/status  std_msgs/String   JSON trạng thái từng node (từ dòng STAT)
  /eye/events  std_msgs/String   mọi dòng khác master in ra (OK/ERR/WARN/EVT/FAULT/PWR...)
Service:
  /eye/home, /eye/stop, /eye/clear   std_srvs/Trigger
"""
import json
import math
import re
import time

import rclpy
import serial
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

# Lệnh người dùng được phép gửi qua /eye/cmd (tên lệnh đầu dòng).
CMD_WHITELIST = {
    'status', 'home', 'stop', 'clear', 'release', 'enable', 'calib',
    'cfg', 'ik', 'range', 'speed', 'blink', 'help', 'move', 'goto',
}
CMD_ARGS_RE = re.compile(r'^[A-Za-z0-9 .\-+]*$')

STAT_NODE_RE = re.compile(
    r'^STAT n(\d+)\s+(ON|OFF)\s+(\S+)\s+err=(\S+)\s+homed=(\d)\s+sw=(\d)'
    r'\s+pos=(\S+)\s+target=(\S+)')
STAT_SUM_RE = re.compile(r'^STAT fault=(\S+)')
FALSY = {'0', 'false', 'none', 'no', ''}
NUM_NODES = 3


def _to_float(text):
    try:
        return float(text)
    except ValueError:
        return None


class EyeBridge(Node):
    def __init__(self):
        super().__init__('eye_bridge')

        self.declare_parameter('port', '/dev/delta_eye')
        self.declare_parameter('baud', 115200)  # USB CDC bỏ qua tốc độ này
        self.declare_parameter('max_rate_hz', 10.0)  # master giới hạn 15 lệnh/s
        self.declare_parameter('max_tilt', 12.0)
        self.declare_parameter('deadband_deg', 0.3)
        self.declare_parameter('move_ms', 150)
        self.declare_parameter('az_offset', 0.0)
        self.declare_parameter('flip_x', False)
        self.declare_parameter('auto_ready', True)
        self.declare_parameter('status_hz', 1.0)
        self.declare_parameter('reconnect_s', 2.0)
        self.declare_parameter('home_timeout_s', 40.0)

        self.port = None
        self.rx_buf = b''
        self.nodes = {}
        self.fault = False
        self.ready = False
        self.gaze = None          # (az, tilt, twist) mục tiêu mới nhất
        self.last_sent = None     # (az, tilt) đã gửi gần nhất
        self.last_cmd_t = {}      # giới hạn tần số lệnh tự động
        self.last_open_try = 0.0
        self.last_warn_t = {}
        self.ready_wait_t0 = time.monotonic()

        self.pub_ready = self.create_publisher(Bool, 'eye/ready', 10)
        self.pub_status = self.create_publisher(String, 'eye/status', 10)
        self.pub_events = self.create_publisher(String, 'eye/events', 50)
        self.create_subscription(Vector3, 'eye/gaze', self.on_gaze, 10)
        self.create_subscription(String, 'eye/cmd', self.on_cmd, 10)
        for name, cmd in (('home', 'home'), ('stop', 'stop'), ('clear', 'clear')):
            self.create_service(
                Trigger, f'eye/{name}',
                lambda req, res, c=cmd: self.on_trigger(c, res))

        rate = max(1.0, min(15.0, self.get_parameter('max_rate_hz').value))
        self.create_timer(1.0 / rate, self.send_look)
        self.create_timer(0.02, self.read_serial)
        self.create_timer(1.0 / max(0.2, self.get_parameter('status_hz').value),
                          self.poll_status)
        self.create_timer(0.5, self.manage_ready)

        self.open_port()

    # ------------------------------------------------------------ serial --
    def open_port(self):
        self.last_open_try = time.monotonic()
        name = self.get_parameter('port').value
        try:
            p = serial.Serial()
            p.port = name
            p.baudrate = self.get_parameter('baud').value
            p.timeout = 0
            p.dtr = False   # tránh reset board khi mở cổng
            p.rts = False
            p.open()
            p.reset_input_buffer()
            self.port = p
            self.rx_buf = b''
            self.nodes.clear()
            self.fault = False
            self.set_ready(False)
            self.ready_wait_t0 = time.monotonic()
            self.get_logger().info(f'Đã mở {name}')
        except (serial.SerialException, OSError) as e:
            self.port = None
            self.warn_throttled('open', f'Không mở được {name}: {e}', 10.0)

    def close_port(self):
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = None
        self.set_ready(False)

    def write_line(self, line):
        if self.port is None:
            return False
        try:
            self.port.write((line + '\n').encode('utf-8'))
            return True
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Lỗi ghi serial: {e}')
            self.close_port()
            return False

    def read_serial(self):
        if self.port is None:
            if time.monotonic() - self.last_open_try >= self.get_parameter('reconnect_s').value:
                self.open_port()
            return
        try:
            n = self.port.in_waiting
            if n:
                self.rx_buf += self.port.read(n)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Mất kết nối serial: {e}')
            self.close_port()
            return
        while b'\n' in self.rx_buf:
            raw, self.rx_buf = self.rx_buf.split(b'\n', 1)
            line = raw.decode('utf-8', errors='replace').strip()
            if line:
                self.handle_line(line)
        if len(self.rx_buf) > 8192:   # dữ liệu rác, không có xuống dòng
            self.rx_buf = b''

    # ----------------------------------------------------------- parsing --
    def handle_line(self, line):
        m = STAT_NODE_RE.match(line)
        if m:
            n = int(m.group(1))
            self.nodes[n] = {
                'online': m.group(2) == 'ON',
                'state': m.group(3),
                'err': m.group(4),
                'homed': m.group(5) == '1',
                'switch': m.group(6) == '1',
                'pos_deg': _to_float(m.group(7)),
                'target_deg': _to_float(m.group(8)),
            }
            self.publish_status()
            return
        m = STAT_SUM_RE.match(line)
        if m:
            self.fault = m.group(1).lower() not in FALSY
            return
        if line.startswith('FAULT'):
            self.fault = True
            self.set_ready(False)
        self.pub_events.publish(String(data=line))
        if line.startswith(('ERR', 'FAULT')):
            self.get_logger().warn(line)

    def publish_status(self):
        data = {'fault': self.fault, 'ready': self.ready,
                'nodes': {str(k): v for k, v in sorted(self.nodes.items())}}
        self.pub_status.publish(String(data=json.dumps(data, ensure_ascii=False)))

    def set_ready(self, value):
        if value != self.ready:
            self.ready = value
            self.get_logger().info('READY' if value else 'NOT READY')
        self.pub_ready.publish(Bool(data=self.ready))

    # ----------------------------------------------------- ready manager --
    def rate_limited(self, key, period):
        now = time.monotonic()
        if now - self.last_cmd_t.get(key, -1e9) >= period:
            self.last_cmd_t[key] = now
            return True
        return False

    def poll_status(self):
        if self.port is not None:
            self.write_line('status')

    def manage_ready(self):
        if self.port is None:
            return
        nodes = [self.nodes.get(i) for i in range(1, NUM_NODES + 1)]
        online = all(n and n['online'] for n in nodes)
        in_error = self.fault or any(n and n['state'].upper() == 'ERROR' for n in nodes)
        homed = online and all(n['homed'] for n in nodes)
        busy_home = any(n and n['state'].upper() == 'HOMING' for n in nodes)
        usable = online and homed and not in_error and not any(
            n['state'].upper() in ('DISABLED', 'HOMING') for n in nodes)
        self.set_ready(usable)
        if usable or not self.get_parameter('auto_ready').value:
            return
        if in_error:
            if self.rate_limited('clear', 3.0):
                self.get_logger().info('Lỗi/FAULT: gửi clear')
                self.write_line('clear')
        elif online and not homed and not busy_home:
            if self.rate_limited('home', 10.0):
                self.get_logger().info('Chưa home: gửi home')
                self.write_line('home')
        elif not online:
            waited = time.monotonic() - self.ready_wait_t0
            if waited > self.get_parameter('home_timeout_s').value:
                self.warn_throttled('ready', 'Chờ node online quá lâu '
                                    '(kiểm tra nguồn 12 V của 3 board)', 10.0)

    # ------------------------------------------------------------ inputs --
    def on_gaze(self, msg):
        self.gaze = (msg.x, msg.y, msg.z)

    def send_look(self):
        if self.gaze is None or self.port is None:
            return
        if not self.ready:
            self.warn_throttled('notready', 'Bỏ qua look: robot chưa sẵn sàng', 5.0)
            return
        az, tilt, twist = self.gaze
        if not all(math.isfinite(v) for v in (az, tilt, twist)):
            return
        if self.get_parameter('flip_x').value:
            az = -az
        az = (az + self.get_parameter('az_offset').value) % 360.0
        tilt = min(max(tilt, 0.0), self.get_parameter('max_tilt').value)
        if self.last_sent is not None:
            daz = abs((az - self.last_sent[0] + 180.0) % 360.0 - 180.0)
            dtilt = abs(tilt - self.last_sent[1])
            # khi tilt gần 0 thì az không còn ý nghĩa
            if dtilt < self.get_parameter('deadband_deg').value and \
                    (daz < self.get_parameter('deadband_deg').value or tilt < 0.5):
                return
        ms = int(self.get_parameter('move_ms').value)
        if self.write_line(f'look {az:.1f} {tilt:.2f} {twist:.2f} {ms}'):
            self.last_sent = (az, tilt)

    def on_cmd(self, msg):
        parts = msg.data.strip().split()
        if not parts or parts[0].lower() not in CMD_WHITELIST or \
                not CMD_ARGS_RE.match(msg.data):
            self.get_logger().warn(f'Lệnh bị từ chối: {msg.data!r}')
            return
        self.write_line(' '.join(parts))

    def on_trigger(self, cmd, response):
        ok = self.write_line(cmd)
        response.success = ok
        response.message = f"đã gửi '{cmd}'" if ok else 'serial chưa mở'
        return response

    def warn_throttled(self, key, text, period):
        now = time.monotonic()
        if now - self.last_warn_t.get(key, -1e9) >= period:
            self.last_warn_t[key] = now
            self.get_logger().warn(text)

    # ---------------------------------------------------------- shutdown --
    def shutdown(self):
        if self.port is not None:
            self.write_line('look 0 0 0 800')   # về giữa, giống eye_movie.py
            time.sleep(0.05)
        self.close_port()


def main(args=None):
    rclpy.init(args=args)
    node = EyeBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
