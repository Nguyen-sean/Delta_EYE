"""Thay vai trò master3.py trên Pi: nói chuyện với các node qua USB. Không phụ thuộc ROS."""
import glob
import os
import struct
import time

from . import spm_ik as K

# Phải giống proto3.py
EYES = {1: (1, 2, 3), 2: (4, 5, 6)}
M_HELLO, M_EVENT, M_STATUS, M_CFG = 0x90, 0x91, 0x92, 0x93
HELLO_FMT = '<BBHBiHH'
STATUS_FMT = '<BBBBiihHHH'
CFG_KEYS = ('min', 'max', 'homedir', 'maxhz', 'accel', 'homefast', 'homeslow', 'led', 'enc', 'encdir')
CFG_FMT = '<' + 'f' * len(CFG_KEYS)
ST_DISABLED, ST_IDLE, ST_HOMING, ST_MOVING, ST_ERROR = range(5)
STATE_NAMES = ('DISABLED', 'IDLE', 'HOMING', 'MOVING', 'ERROR')
F_HOMED, F_ENC_OK, F_RESTORED = 0x01, 0x08, 0x10
ERR_NAMES = ('NONE', 'HOME_NOT_FOUND', 'HOME_STUCK', 'LOST_STEP', 'LINK_LOST',
             'MOTION_TIMEOUT', 'INTERNAL', 'STALL', 'ENCODER')

SYNC_S, QUERY_S, SCAN_S, OFFLINE_S = 0.25, 0.2, 2.0, 1.0


def open_serial(path):
    import serial
    p = serial.Serial()
    p.port, p.baudrate, p.timeout, p.write_timeout = path, 115200, 0, 0.05
    # Không đụng tới DTR/RTS: hạ lần lượt 2 chân này làm ESP32-C3 (USB JTAG) tự reset.
    p.open()
    p.reset_input_buffer()
    return p


class Link:
    def __init__(self, path, port):
        self.path, self.port, self.buf, self.node = path, port, b'', None

    def lines(self):
        n = self.port.in_waiting
        if n:
            self.buf += self.port.read(n)
        *done, self.buf = self.buf.split(b'\n')
        self.buf = self.buf[-512:]
        return [d.decode('utf-8', 'replace').strip() for d in done]

    def send(self, line):
        self.port.write((line + '\n').encode())


class Node:
    def __init__(self, nid):
        self.id = nid
        self.link = None
        self.boot_id = self.evt_ack = self.flags = self.err = self.target = self.pos = 0
        self.state = None
        self.cfg = None
        self.last_rx = -1e9
        self.sent = None        # đích (mili-độ) đã gửi gần nhất

    @property
    def homed(self):
        return bool(self.flags & F_HOMED)


class Rig:
    def __init__(self, eyes=(1,), neutral_file='neutral3.txt', motor_sign=(1,) * 6,
                 deadband_deg=0.05, log=print, open_port=open_serial,
                 list_ports=lambda: glob.glob('/dev/ttyACM*'), clock=time.monotonic):
        self.eyes = tuple(eyes)
        self.ids = [i for e in self.eyes for i in EYES[e]]
        self.nodes = {i: Node(i) for i in self.ids}
        self.neutral_file = os.path.expanduser(neutral_file)
        self.sign = tuple(motor_sign)
        self.deadband = int(deadband_deg * 1000)
        self.log, self.open_port, self.list_ports, self.clock = log, open_port, list_ports, clock
        self.links = {}
        self.on_imu = None      # hàm(địa chỉ, (gx, gy, gz)) nhận dữ liệu từ node IMU
        self.fault = None
        self.th0 = K.ik(0, 0, 0)
        self.neutral = self._load_neutral()
        self.t_sync = self.t_query = self.t_scan = -1e9

    # ---------- liên lạc ----------
    def service(self):
        now = self.clock()
        if now - self.t_scan >= SCAN_S:
            self.t_scan = now
            self._scan()
        for link in list(self.links.values()):
            try:
                for line in link.lines():
                    self._line(link, line, now)
            except OSError as ex:
                self._drop(link, ex)
        if now - self.t_sync >= SYNC_S:
            self.t_sync = now
            for link in list(self.links.values()):
                n = self.nodes.get(link.node)
                if n:
                    self._send(link, 'S {} {}'.format(n.boot_id, n.evt_ack))
        if now - self.t_query >= QUERY_S:
            self.t_query = now
            for link in list(self.links.values()):
                n = self.nodes.get(link.node)
                self._send(link, 'Q')
                if n and n.cfg is None:
                    self._send(link, 'G')
        for n in self.nodes.values():
            if n.link and n.state is not None and now - n.last_rx > OFFLINE_S:
                n.state = None
                self.set_fault('n{} không trả lời'.format(n.id))

    def _scan(self):
        for path in self.list_ports():
            if path not in self.links:
                try:
                    self.links[path] = Link(path, self.open_port(path))
                except OSError as ex:
                    self.log('Không mở được {}: {}'.format(path, ex))

    def _drop(self, link, why):
        self.links.pop(link.path, None)
        try:
            link.port.close()
        except OSError:
            pass
        n = self.nodes.get(link.node)
        if n and n.link is link:
            n.link, n.state, n.flags = None, None, 0
            self.set_fault('n{} mất cổng USB ({})'.format(n.id, why))

    def _send(self, link, line):
        try:
            link.send(line)
        except OSError as ex:
            self._drop(link, ex)

    def _to(self, nid, line):
        n = self.nodes[nid]
        if n.link:
            self._send(n.link, line)

    def _line(self, link, line, now):
        if line.startswith('I '):
            try:
                _, addr, *g = line.split()
                addr, g = int(addr, 16), tuple(int(v) for v in g)
            except ValueError:
                return
            if len(g) == 3 and self.on_imu:
                self.on_imu(addr, g)
            return
        if not line.startswith('@ '):
            if line:
                self.log('[{}] {}'.format('n{}'.format(link.node) if link.node else link.path, line))
            return
        try:
            _, typ, nid, hexdata = line.split()
            typ, nid, data = int(typ, 16), int(nid), bytes.fromhex(hexdata)
        except ValueError:
            return
        link.node = nid
        n = self.nodes.get(nid)
        if n is None:
            return
        n.link, n.last_rx = link, now
        if typ == M_HELLO and len(data) == struct.calcsize(HELLO_FMT):
            self._hello(n, data)
        elif typ in (M_EVENT, M_STATUS) and len(data) == struct.calcsize(STATUS_FMT):
            self._status(n, data, typ == M_EVENT)
        elif typ == M_CFG and len(data) == struct.calcsize(CFG_FMT):
            n.cfg = {k: round(v, 3) for k, v in zip(CFG_KEYS, struct.unpack(CFG_FMT, data))}

    def _hello(self, n, data):
        _, _, boot_id, flags, pos, _, _ = struct.unpack(HELLO_FMT, data)
        if boot_id == n.boot_id:
            return
        had_position = n.homed
        n.boot_id, n.evt_ack, n.flags, n.sent = boot_id, 0, flags, None
        n.pos = n.target = pos
        n.state = ST_IDLE
        if had_position and not flags & F_RESTORED:
            self.set_fault('n{} khởi động lại, mất vị trí'.format(n.id))

    def _status(self, n, data, is_event):
        evt, state, err, flags, pos, target, *_ = struct.unpack(STATUS_FMT, data)
        if is_event:
            if evt == n.evt_ack:
                return
            n.evt_ack = evt
        was_homed, old_err = n.homed, n.err
        n.state, n.err, n.flags, n.pos, n.target = state, err, flags, pos, target
        if err and err != old_err:
            self.set_fault('n{} {}'.format(n.id, ERR_NAMES[err] if err < len(ERR_NAMES) else err))
        elif was_homed and not n.homed and state not in (ST_HOMING, ST_DISABLED):
            self.set_fault('n{} mất home'.format(n.id))

    # ---------- lệnh ----------
    def set_fault(self, reason):
        if self.fault is None:
            self.log('FAULT: ' + reason)
        self.fault = reason
        self.stop()

    def stop(self):
        for link in list(self.links.values()):
            self._send(link, 'X')

    def clear(self):
        self.fault = None
        for i in self.ids:
            self.nodes[i].err = 0
            self.nodes[i].sent = None
            self._to(i, 'C')

    def why_not_ready(self, need_homed=True):
        if self.fault:
            return 'FAULT: ' + self.fault
        for n in self.nodes.values():
            if not n.link or n.state is None:
                return 'n{} chưa kết nối'.format(n.id)
            if n.state in (ST_HOMING, ST_ERROR, ST_DISABLED):
                return 'n{} đang {}'.format(n.id, STATE_NAMES[n.state])
            if need_homed and not n.homed:
                return 'n{} chưa home'.format(n.id)
            if need_homed and n.cfg is None:
                return 'n{} chưa đọc được cấu hình'.format(n.id)
        return None

    def home(self):
        missing = [i for i in self.ids if not self.nodes[i].link]
        if self.fault or missing:
            return self.fault or 'chưa thấy node {}'.format(missing)
        for i in self.ids:
            n = self.nodes[i]
            n.state, n.err, n.sent = ST_HOMING, 0, None
            n.flags &= ~F_HOMED
            self._to(i, 'H')
        return None

    def set_speed(self, maxhz=0, accel=0):
        """Đổi tốc độ/gia tốc. Node LƯU vào config3.json. 0 = giữ nguyên."""
        for key, val in (('maxhz', maxhz), ('accel', accel)):
            if val > 0:
                for i in self.ids:
                    self._to(i, 'K {} {}'.format(CFG_KEYS.index(key), val))
                    self.nodes[i].cfg = None

    def move(self, targets, dur_ms=0):
        """targets: {node: độ}. dur_ms = 0 là chạy nhanh hết mức. Trả về lý do nếu từ chối."""
        why = self.why_not_ready()
        if why:
            return why
        for i, deg in targets.items():
            c = self.nodes[i].cfg
            if not c['min'] <= deg <= c['max']:
                return 'n{} cần {:.2f} độ, ngoài hành trình {:g}..{:g}'.format(i, deg, c['min'], c['max'])
        for i, deg in targets.items():
            n, mdeg = self.nodes[i], int(round(deg * 1000))
            if n.sent is None or abs(mdeg - n.sent) >= self.deadband:
                n.sent = mdeg
                self._to(i, 'M {} {}'.format(int(dur_ms), mdeg))
        return None

    def look(self, az, tilt, twist=0.0, dur_ms=0):
        targets = {}
        for e in self.eyes:
            if e not in self.neutral:
                return 'mắt {} chưa calib'.format(e)
            try:
                th = K.ik(az, tilt, twist)
            except ValueError as ex:
                return str(ex)
            for leg, nid in enumerate(EYES[e]):
                targets[nid] = self.neutral[e][leg] + self.sign[nid - 1] * K.wrap180(th[leg] - self.th0[leg])
        return self.move(targets, dur_ms)

    # ---------- calib ----------
    def calib(self):
        why = self.why_not_ready()
        if why:
            return why
        if any(n.state != ST_IDLE for n in self.nodes.values()):
            return 'các node phải đứng yên'
        for e in self.eyes:
            self.neutral[e] = [self.nodes[i].target / 1000 for i in EYES[e]]
        os.makedirs(os.path.dirname(self.neutral_file) or '.', exist_ok=True)
        with open(self.neutral_file, 'w') as f:
            for e, v in sorted(self.neutral.items()):
                f.write('{} {:.3f} {:.3f} {:.3f}\n'.format(e, *v))
        return None

    def _load_neutral(self):
        """Cùng định dạng neutral3.txt của master3: 'mắt d1 d2 d3'."""
        out = {}
        try:
            with open(self.neutral_file) as f:
                for line in f:
                    p = line.split()
                    if len(p) == 4:
                        out[int(p[0])] = [float(x) for x in p[1:]]
        except (OSError, ValueError):
            pass
        return out

    def status(self):
        return {'fault': self.fault, 'ready': self.why_not_ready() is None,
                'nodes': {i: {'port': n.link.path if n.link else None,
                              'state': None if n.state is None else STATE_NAMES[n.state],
                              'homed': n.homed, 'encoder': bool(n.flags & F_ENC_OK),
                              'pos_deg': n.pos / 1000, 'target_deg': n.target / 1000}
                          for i, n in self.nodes.items()}}
