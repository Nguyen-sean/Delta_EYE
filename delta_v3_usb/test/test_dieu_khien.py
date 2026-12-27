"""Gõ phím thật vào dieu_khien.py, chạy cùng vor_node và ROS 2 thật; chỉ robot là giả (robot_gia.py).
Chạy TRONG container không thấy /dev của máy:  ./test/test_dieu_khien.sh"""
import json
import os
import pty
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.expanduser('~/ros2_ws')
sys.path.insert(0, os.path.join(WS, 'src/delta_eye_v3'))
from delta_eye_v3 import spm_ik as K    # noqa: E402

STATE_FILE, UNPLUG_FILE = '/tmp/robot_gia.json', '/tmp/robot_gia.rut'
failed = 0


def check(name, ok, extra=''):
    global failed
    failed += not ok
    print('PASS' if ok else 'FAIL', name, '' if ok else extra, flush=True)


class Phim:
    """dieu_khien trong một terminal giả."""
    def __init__(self):
        self.fd, slave = pty.openpty()
        self.p = subprocess.Popen(['bash', WS + '/2_dieu_khien.sh'], stdin=slave, stdout=slave,
                                  stderr=slave, start_new_session=True,
                                  preexec_fn=lambda: __import__('fcntl').ioctl(0, __import__('termios').TIOCSCTTY, 0))
        os.close(slave)
        os.set_blocking(self.fd, False)
        self.text = ''
        self.wait_prompt(20)

    def read(self):
        try:
            self.text += os.read(self.fd, 65536).decode('utf-8', 'replace')
        except OSError:
            pass
        return self.text

    def wait_prompt(self, sec):
        end = time.time() + sec
        while time.time() < end and not self.read().endswith('> '):
            time.sleep(0.02)
        return self.text

    def go(self, key, sec=8):
        """Gõ phím + Enter, trả về những gì chương trình in ra."""
        self.text = ''
        os.write(self.fd, (key + '\n').encode())
        time.sleep(0.05)
        self.wait_prompt(sec)
        return self.text.split('\n', 1)[-1].rstrip('> ').strip()

    def end(self, data):
        self.text = ''
        os.write(self.fd, data)
        try:
            code = self.p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(self.p.pid, signal.SIGKILL)
            code = 'treo'
        return code, self.read()


def robot():
    with open(STATE_FILE) as f:
        return json.load(f)


def moves():
    return sum(s.startswith('M') for seen in robot()['seen'] for s in seen)


def until(fn, sec):
    end = time.time() + sec
    while time.time() < end and not fn():
        time.sleep(0.05)
    return fn()


def at(want, tol=0.1):
    return all(abs(a - b) < tol for a, b in zip(robot()['deg'], want))


def huong(az, tilt):
    return [12.8 + K.wrap180(a - b) for a, b in zip(K.ik(az, tilt), K.ik(0, 0))]


sim = subprocess.Popen([sys.executable, '-B', HERE + '/robot_gia.py'])
assert until(lambda: os.path.exists(STATE_FILE), 10), 'robot giả không chạy'
subprocess.run(['bash', '-c', 'source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && '
                'colcon build --packages-select delta_eye_v3'], check=True, stdout=subprocess.DEVNULL)

# ---------- chưa bật vor_node ----------
k = Phim()
out = k.go('x')
check('chưa có vor_node: gõ x thì báo', 'vor_node' in out, repr(out))
check('chưa có vor_node: gõ w không báo thành công', k.go('w') != '')
check('chưa có vor_node: gõ h thì báo', 'vor_node' in k.go('h'))

# ---------- bật vor_node, chưa home ----------
log = open('/tmp/vor.log', 'w')
vor = subprocess.Popen(['bash', WS + '/1_chay_mat.sh'], stdout=log, stderr=log, start_new_session=True)
assert until(lambda: 'Giữ yên' in open('/tmp/vor.log').read(), 40), open('/tmp/vor.log').read()
time.sleep(3)
out = k.go('x')
check('chưa home: gõ x bị từ chối và nói lý do', 'home' in out, repr(out))
k.go('w')
time.sleep(0.5)
check('chưa home: không có lệnh quay nào', moves() == 0, robot()['seen'])

# ---------- gõ x khi đang home ----------
out = k.go('h')
check('h: nhận lệnh home', 'OK' in out, repr(out))
out = k.go('x')
check('đang home: gõ x bị từ chối và nói lý do', out != '', repr(out))
check('home xong', until(lambda: all(d < 0.7 for d in robot()['deg'])
                         and set(robot()['state']) == {'IDLE'}, 15), robot())
time.sleep(1.2)
out = k.go('w')
time.sleep(1)
check('x bị từ chối thì w cũng không được chạy', moves() == 0, robot()['seen'])

# ---------- chạy bình thường ----------
out = k.go('x')
check('x: về giữa 12.8 độ', until(lambda: at([12.8] * 3), 4), robot()['deg'])
for key, az in (('d', 0), ('w', 90), ('a', 180), ('s', 270)):
    k.go(key)
    check('{}: motor tới đúng hướng {}'.format(key, az), until(lambda: at(huong(az, 5)), 4),
          (robot()['deg'], huong(az, 5)))
for key in 'wsad':
    k.go(key)
check('gõ liên tiếp: dừng ở phím cuối', until(lambda: at(huong(0, 5)), 4), robot()['deg'])
check('phím lạ: in lại menu, không quay', 'h = home' in k.go('z') and at(huong(0, 5)))
k.go('x')
check('x lần nữa: về giữa', until(lambda: at([12.8] * 3), 4), robot()['deg'])
check('mọi lệnh quay nằm trong hành trình 0.5..25.71', all(
    500 <= int(s.split()[2]) <= 25710 for seen in robot()['seen'] for s in seen if s[0] == 'M'))

# ---------- lỗi giữa chừng ----------
open(UNPLUG_FILE, 'w').close()
time.sleep(1.2)
n = moves()
out = k.go('w')
time.sleep(0.5)
check('rút cáp node 1: gõ w thì báo lỗi', 'USB' in out, repr(out))
check('rút cáp node 1: không gửi lệnh quay', moves() == n)
out = k.go('h')
check('đang lỗi: h không bảo "đợi home xong"', 'USB' in out and 'Đợi' not in out, repr(out))

# ---------- thoát ----------
code, out = k.end(b'\x03')
check('Ctrl+C: thoát gọn, không Traceback', code == 0 and 'Traceback' not in out, (code, out))
k = Phim()
code, out = k.end(b'q\n')
check('q: thoát gọn', code == 0 and 'Traceback' not in out, (code, out))

os.killpg(vor.pid, signal.SIGINT)
try:
    vor.wait(10)
except subprocess.TimeoutExpired:
    os.killpg(vor.pid, signal.SIGKILL)
sim.kill()
if 'Traceback' in open('/tmp/vor.log').read():
    check('vor_node không có Traceback', False, open('/tmp/vor.log').read())
print('LỖI:', failed)
sys.exit(1 if failed else 0)
