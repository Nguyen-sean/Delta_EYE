"""Ra lệnh cho mọi node IMU đo lệch gyro và lưu vào flash. Để board ĐỨNG YÊN (khoảng 10 giây).
Chạy (tắt vor_node trước):  ~/.mpremote-venv/bin/python -B test/calib_imu.py"""
import glob
import time

import serial


def read(p, sec, stop=None):
    end, buf = time.time() + sec, b''
    while time.time() < end:
        buf += p.read(4096)
        if stop and any(stop in l for l in buf.split(b'\n')[:-1]):
            break
    return buf.decode('utf-8', 'replace').split('\n')[:-1]     # dòng đầu cụt thì mean() tự bỏ


def mean(lines):
    d = [[int(v) / 65.5 for v in l.split()[2:]] for l in lines if l.startswith('I ') and len(l.split()) == 5]
    return [round(sum(c) / len(c), 2) for c in zip(*d)]


found = 0
for path in sorted(glob.glob('/dev/serial/by-id/*')):
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = path, 115200, 0.1
    p.open()
    if not any(l.startswith('I ') for l in read(p, 0.6)):     # không phải node IMU
        p.close()
        continue
    found += 1
    mac = path.split('unit_')[1].split('-')[0]
    p.reset_input_buffer()
    print(mac, 'trước:', mean(read(p, 2)), 'độ/s  -> đang đo...', flush=True)
    p.write(b'\nCAL\n')
    res = [l.strip() for l in read(p, 12, b'CAL ') if l.startswith('CAL')]
    print(mac, res or 'KHÔNG trả lời')
    p.reset_input_buffer()
    print(mac, 'sau:  ', mean(read(p, 2)), 'độ/s')
    p.close()
print('Số node IMU:', found)
