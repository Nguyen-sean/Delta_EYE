# node_usb.py - chạy node3.py (V3) hoặc node4.py (V4), giữ nguyên, nhưng nhận lệnh qua USB thay cho ESP-NOW.
# Nạp lên mỗi node: nodeN.py, protoN.py (N = 3 hoặc 4), và file này với tên main.py.
#
# Cách làm: thay đối tượng ESPNow bằng UsbLink có cùng các hàm (add_peer/any/irecv/send),
# nên toàn bộ phần motor, homing, encoder, bảo vệ của node3 không đổi.
#
# Pi -> node (1 dòng 1 lệnh):
#   S boot_id evt_ack | M dur_ms mdeg | K chỉ_số giá_trị
#   H home | X stop | C clear | R release | E enable | I nháy đèn | G đọc cfg | Q hỏi trạng thái
# Node -> Pi: "@ <loại hex> <node> <payload hex>". Dòng không bắt đầu bằng '@' là log.
import sys
import select
import struct
import machine
from binascii import hexlify
try:                        # bộ robot 2 (V4)
    import proto4 as P
    import node4 as N
except ImportError:         # bộ robot 1 (V3)
    import proto3 as P
    import node3 as N

SIMPLE = {'H': P.C_HOME, 'X': P.C_STOP, 'C': P.C_CLEAR, 'R': P.C_RELEASE, 'E': P.C_ENABLE,
          'I': P.C_IDENT, 'G': P.C_GETCFG, 'Q': P.C_QUERY}


class UsbLink:
    MAX_CHARS = 16      # đọc tối đa mỗi vòng lặp, để không làm trễ xung STEP

    def __init__(self):
        self.poll = select.poll()
        self.poll.register(sys.stdin, select.POLLIN)
        self.master = P.mac_bytes(P.MASTER_MAC)
        self.buf = ''
        self.inbox = []
        self.seq = 0

    def read_char(self):
        return sys.stdin.read(1) if self.poll.poll(0) else None

    def write(self, text):
        sys.stdout.write(text)

    def add_peer(self, mac):
        pass

    def any(self):
        for _ in range(self.MAX_CHARS):
            ch = self.read_char()
            if not ch:
                break
            if ch in '\r\n':
                line, self.buf = self.buf, ''
                self.parse(line)
            elif len(self.buf) < 64:
                self.buf += ch
        return bool(self.inbox)

    def irecv(self, t=0):
        return self.inbox.pop(0) if self.inbox else (None, None)

    def parse(self, line):
        a = line.split()
        if not a:
            return
        try:
            payload = b''
            n = P.NUM_NODES
            if a[0] == 'S':
                typ = P.C_SYNC
                payload = struct.pack(P.SYNC_FMT, *([int(a[1])] * n + [int(a[2])] * n + [0]))
            elif a[0] == 'M':
                typ = P.C_MOVE
                payload = struct.pack(P.MOVE_FMT, int(a[1]), *([int(a[2])] * n))
            elif a[0] == 'K':
                typ = P.C_SETCFG
                payload = struct.pack(P.SETCFG_FMT, int(a[1]), float(a[2]))
            else:
                typ = SIMPLE[a[0]]
        except (ValueError, IndexError, KeyError):
            return
        self.seq = (self.seq + 1) & 0xFFFF
        self.inbox.append((self.master, P.pack(typ, P.ALL_NODES, self.seq, payload)))

    def send(self, peer, msg, sync=True):
        typ, node, _, payload = P.unpack(msg)
        self.write('@ {:02x} {} {}\n'.format(typ, node, hexlify(payload).decode()))


# Không bật Wi-Fi: ESP32-C3 hết bộ nhớ khi bật (WiFi Out of Memory) và chạy USB cũng không cần.
# MAC đọc thẳng từ chip: machine.unique_id() trên ESP32 chính là MAC Wi-Fi STA.
def init_usb():
    return UsbLink(), machine.unique_id()


def load_node_id():
    mac = machine.unique_id()
    nid = P.node_id_of(mac)
    if nid is None:
        print("LỖI: MAC {} chưa có trong NODE_MACS".format(P.mac_str(mac)))
    return nid


P.init_espnow = init_usb
N.load_node_id = load_node_id

if __name__ == '__main__':
    N.main()
