"""Robot giả chạy theo thời gian thật: 3 node (node3.py + node_usb.py THẬT, phần cứng giả từ sim_v3.py),
mỗi node là 1 cổng /dev/ttyACMx giả (pty). CHỈ chạy trong container không thấy /dev của máy
(test_dieu_khien.sh lo việc này); nếu đã có cổng ttyACM thật thì dừng ngay.

Ghi trạng thái ra /tmp/robot_gia.json: góc motor thật, trạng thái node, các lệnh đã nhận.
Tạo file /tmp/robot_gia.rut để "rút cáp" node 1."""
import glob
import json
import os
import pty
import sys
import time
import tty

if glob.glob('/dev/ttyACM*'):
    sys.exit('Có cổng /dev/ttyACM* thật: KHÔNG chạy robot giả ở đây')

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(ROOT, 'firmware')]

# lấy phần giả lập phần cứng của sim_v3 (phần trước khi nạp firmware), giống test_usb.py
src = open(os.path.join(HERE, 'sim_v3.py'), encoding='utf-8').read()
exec(src[:src.index('import proto3 as P')].replace('os.path.abspath(__file__)', repr(HERE + '/x')))

import proto3 as P                      # noqa: E402
import node3                            # noqa: E402
sys.modules['proto4'] = None            # ép node_usb dùng V3
import node_usb                         # noqa: E402

node3.load_cfg = lambda: dict(node3.CFG_DEFAULT)
node3.save_cfg = lambda cfg: None
node3.print = lambda *a, **k: None

STATE_FILE, UNPLUG_FILE = '/tmp/robot_gia.json', '/tmp/robot_gia.rut'


class PtyLink(node_usb.UsbLink):
    def __init__(self, fd):
        self.fd, self.rx, self.buf, self.inbox, self.seq = fd, '', '', [], 0
        self.master = P.mac_bytes(P.MASTER_MAC)
        self.seen = []                  # lệnh có thể làm motor chạy hoặc dừng

    def poll_fd(self):
        try:
            self.rx += os.read(self.fd, 4096).decode('ascii', 'replace')
        except OSError:                 # chưa có dữ liệu / phía Pi chưa mở cổng
            pass

    def read_char(self):
        c, self.rx = self.rx[:1], self.rx[1:]
        return c or None

    def parse(self, line):
        if line[:1] in ('H', 'M', 'X', 'C', 'R', 'E', 'K'):
            self.seen.append(line)
        super().parse(line)

    def write(self, text):
        try:
            os.write(self.fd, text.encode())
        except OSError:
            pass


boards = []
for i in (1, 2, 3):
    mac = next(P.mac_bytes(m) for m, n in P.NODE_MACS.items() if n == i)
    b = Board('n%d' % i, mac)
    b.motor = Motor(b, pos=300 + 50 * i, encdir=1, offset=100 * i)
    CTX[0] = b
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    os.chmod(os.ttyname(slave), 0o666)
    path = '/dev/ttyACM%d' % (i - 1)
    os.symlink(os.ttyname(slave), path)
    link = PtyLink(master)
    P.init_espnow = lambda link=link, mac=mac: (link, mac)
    boards.append((b, node3.Node(i, node3.StatusLed(False)), link, path, slave))

print('Robot giả sẵn sàng', flush=True)
t0, last_save = time.monotonic(), 0.0
while True:
    now = time.monotonic() - t0
    for b, n, link, path, slave in boards:
        link.poll_fd()
    while CLOCK[0] < now * 1e6:
        CLOCK[0] += 100
        for b, n, *_ in boards:
            CTX[0] = b
            n.ax.update()
            n.service()
    if os.path.exists(UNPLUG_FILE) and boards[0][3]:
        b, n, link, path, slave = boards[0]
        os.unlink(path)
        os.close(slave)
        os.close(link.fd)
        boards[0] = (b, n, link, None, None)
    if now - last_save >= 0.05:
        last_save = now
        with open(STATE_FILE + '.tmp', 'w') as f:
            json.dump({'t': now, 'deg': [b.motor.pos / node3.STEPS_PER_DEG for b, *_ in boards],
                       'state': [P.STATE_NAMES[n.state] for _, n, *_ in boards],
                       'seen': [link.seen for _, _, link, *_ in boards]}, f)
        os.replace(STATE_FILE + '.tmp', STATE_FILE)
    time.sleep(0.002)
