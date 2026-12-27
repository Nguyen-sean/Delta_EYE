"""Xem trực tiếp 1 IMU và hướng mắt VOR sẽ tính. KHÔNG điều khiển motor.
Chạy:  ~/.mpremote-venv/bin/python -B test/xem_imu.py [số giây]     (Ctrl+C để dừng)"""
import glob
import os
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'ros2_ws/src/delta_eye_v3'))
from delta_eye_v3.imu import UsbImu   # noqa: E402
from delta_eye_v3.vor import Vor      # noqa: E402


def find_port():
    """Cổng nào đang gửi dòng 'I ...' thì là node IMU. Chỉ nghe, không gửi gì."""
    for path in sorted(glob.glob('/dev/ttyACM*')):
        p = serial.Serial()
        p.port, p.baudrate, p.timeout = path, 115200, 0.2
        p.open()
        data = p.read(200)
        if b'\nI ' in data:
            return p
        p.close()
    sys.exit('Không thấy node IMU nào đang gửi dữ liệu')


port = find_port()
port.reset_input_buffer()
imu, vor = UsbImu(), Vor(leak_s=0)          # leak_s=0: không tự về giữa, để dễ đọc góc
limit = float(sys.argv[1]) if len(sys.argv) > 1 else 1e9
start = last = shown = time.monotonic()
buf, t_prev = b'', None
print('Cổng', port.port, '- ĐỂ YÊN IMU 2 giây để đo lệch...')
try:
    while time.monotonic() - start < limit:
        buf += port.read(port.in_waiting or 1)
        *lines, buf = buf.split(b'\n')
        for line in lines:
            a = line.split()
            if len(a) != 5 or a[0] != b'I':
                continue
            imu.feed([int(v) for v in a[2:]])
            g, now = imu.read(), time.monotonic()
            if g is None:
                continue
            if t_prev is None:
                print('Xong. Xoay IMU quanh từng trục.')
                dt = 0.0
            else:
                dt = 0.01                    # node gửi đều 100 Hz
            t_prev = now
            az, tilt, twist = vor.update(g, dt)
            if now - shown >= 0.1:
                shown = now
                print('\rgóc x %6.1f  y %6.1f  z %6.1f  |  mắt: az %5.1f  tilt %4.1f  twist %5.1f   '
                      % (*vor.r, az, tilt, twist), end='', flush=True)
except KeyboardInterrupt:
    pass
print()
