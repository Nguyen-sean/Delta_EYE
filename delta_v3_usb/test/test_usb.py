"""Chạy node3.py + node_usb.py THẬT (phần cứng giả từ sim_v3.py) nối với rig.py qua USB giả.
Chạy:  python3 -B test/test_usb.py"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(ROOT, 'firmware'), os.path.join(ROOT, 'ros2_ws/src/delta_eye_v3')]

# lấy phần giả lập phần cứng của sim_v3 (phần trước khi nạp firmware)
src = open(os.path.join(HERE, 'sim_v3.py'), encoding='utf-8').read()
exec(src[:src.index('import proto3 as P')].replace('os.path.abspath(__file__)', repr(HERE + '/x')))

V = os.environ.get('VER', '3')
import importlib                        # noqa: E402
P = importlib.import_module('proto' + V)
node3 = importlib.import_module('node' + V)
if V == '3':
    sys.modules['proto4'] = None        # ép node_usb dùng V3
import node_usb                         # noqa: E402
from delta_eye_v3 import rig as R       # noqa: E402
from delta_eye_v3 import spm_ik as K    # noqa: E402
from delta_eye_v3.vor import Vor        # noqa: E402

node3.load_cfg = lambda: dict(node3.CFG_DEFAULT)
node3.save_cfg = lambda cfg: None
node3.print = lambda *a, **k: None


class Port:
    """Hai đầu của một cáp USB."""
    def __init__(self):
        self.to_node, self.to_pi, self.dead = bytearray(), bytearray(), False

    @property
    def in_waiting(self):
        if self.dead:
            raise OSError('rút cáp')
        return len(self.to_pi)

    def read(self, n):
        d, self.to_pi[:n] = bytes(self.to_pi[:n]), b''
        return d

    def write(self, d):
        self.to_node += d

    def close(self):
        pass


class SimLink(node_usb.UsbLink):
    def __init__(self, port):
        self.port, self.buf, self.inbox, self.seq = port, '', [], 0
        self.master = P.mac_bytes(P.MASTER_MAC)

    def read_char(self):
        if not self.port.to_node:
            return None
        c = chr(self.port.to_node[0])
        del self.port.to_node[0]
        return c

    def write(self, text):
        self.port.to_pi += text.encode()


ports, nodes = {}, []
for i in (1, 2, 3):
    mac = next(P.mac_bytes(m) for m, n in P.NODE_MACS.items() if n == i)
    b = Board('n%d' % i, mac)
    b.motor = Motor(b, pos=300 + 50 * i, encdir=1, offset=100 * i)
    CTX[0] = b
    port = Port()
    ports['/dev/ttyACM%d' % (3 - i)] = port      # cố ý đảo thứ tự cổng
    P.init_espnow = lambda port=port, mac=mac: (SimLink(port), mac)
    nodes.append((b, node3.Node(i, node3.StatusLed(False))))

rig = R.Rig(neutral_file=os.path.join(__import__('tempfile').mkdtemp(), 'n.txt'), log=lambda s: None,
            open_port=lambda p: ports[p], list_ports=lambda: [p for p in ports if not ports[p].dead],
            clock=lambda: CLOCK[0] / 1e6)


def run(sec, pi=True, each=None):
    end = CLOCK[0] + int(sec * 1e6)
    t_pi = CLOCK[0]
    while CLOCK[0] < end:
        CLOCK[0] += 100
        for b, n in nodes:
            CTX[0] = b
            n.ax.update()
            n.service()
        if pi and CLOCK[0] >= t_pi:
            t_pi = CLOCK[0] + 5000
            rig.service()
            if each:
                each()


failed = 0


def check(name, ok, extra=''):
    global failed
    failed += not ok
    print('PASS' if ok else 'FAIL', name, extra)


def motor_deg(i):
    return nodes[i][0].motor.pos / node3.STEPS_PER_DEG


run(1.5)
check('nhận đúng node dù cổng đảo', [rig.nodes[i].link.path[-1] for i in (1, 2, 3)] == ['2', '1', '0'])
check('từ chối chạy khi chưa home', rig.look(0, 5) is not None)
check('gửi home', rig.home() is None)
run(8)
check('home xong', rig.why_not_ready() is None, str(rig.why_not_ready()))
check('jog về 12.8 độ', rig.move({1: 12.8, 2: 12.8, 3: 12.8}, 1000) is None)
run(2)
check('motor tới 12.8', all(abs(motor_deg(i) - 12.8) < 0.1 for i in range(3)))
check('calib', rig.calib() is None)
check('look az=90 tilt=8', rig.look(90, 8) is None)
run(2)
want = [12.8 + K.wrap180(a - b) for a, b in zip(K.ik(90, 8, 0), rig.th0)]
check('motor đúng động học', all(abs(motor_deg(i) - want[i]) < 0.1 for i in range(3)))
before = [motor_deg(i) for i in range(3)]
rig.look(90, 8, 5)
run(2)
check('chỉ đổi twist vẫn chạy', all(abs(motor_deg(i) - before[i]) > 0.5 for i in range(3)))

vor, t0 = Vor(leak_s=0), CLOCK[0]
rig.look(0, 0)
run(1)
t0 = CLOCK[0]
errors = []


def shake():
    t = (CLOCK[0] - t0) / 1e6
    w = 5 * 2 * math.pi * 0.3 * math.cos(2 * math.pi * 0.3 * t)   # đầu lắc ±5 độ, 0.3 Hz
    errors.append(rig.look(*vor.update((w, 0, 0), 0.005)))


run(4, each=shake)
check('VOR 0.3 Hz chạy liên tục, không lỗi', rig.fault is None and not any(errors), str(rig.fault))

az, tilt, twist = Vor(leak_s=0).update((0, 100, 0), 0.05)       # đầu quay +5 độ quanh y
v = K.look_vector(az, tilt)
check('mắt quay ngược đầu', abs(v[0] + math.sin(math.radians(5))) < 1e-6 and abs(v[1]) < 1e-6)

rig.move({1: 20, 2: 20, 3: 20}, 8000)      # chuyển động dài 8 giây
run(0.2)
run(2.5, pi=False)
if V == '3':
    check('Pi treo khi đang chạy -> node tự dừng', any(n.state == P.ST_ERROR for _, n in nodes))
else:
    check('Pi treo khi đang chạy -> node phanh dừng', all(n.state == P.ST_IDLE for _, n in nodes)
          and all(motor_deg(i) < 19 for i in range(3)))
run(1)
check('Pi nhận FAULT', rig.fault is not None, str(rig.fault))
rig.clear()
run(1)
check('clear xong sẵn sàng', rig.why_not_ready() is None, str(rig.why_not_ready()))
ports['/dev/ttyACM0'].dead = True
run(0.5)
check('rút cáp -> FAULT', rig.fault is not None and 'USB' in rig.fault)
print('LỖI:', failed)
sys.exit(1 if failed else 0)
