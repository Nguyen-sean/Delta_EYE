# imu_node.py - node IMU: ESP32-C3 đọc 1 hoặc 2 MPU6050, gửi gyro lên Pi qua USB. Nạp với tên main.py.
# Gửi mỗi 10 ms, mỗi IMU 1 dòng: "I <địa chỉ hex> gx gy gz" (số thô, 65.5 = 1 độ/s).
# Nhãn gửi lên: 68 = IMU trên khung, 69 = IMU trên mắt.
# Mỗi board 1 IMU (AD0 -> GND): board nào có MAC trong EYE_MACS thì gửi nhãn 69.
import sys
import select
import struct
import json
from machine import Pin, I2C, unique_id
from neopixel import NeoPixel
from time import sleep_ms, ticks_ms, ticks_add, ticks_diff
from math import sqrt, acos, degrees, atan2, tan, radians

PIN_SCL = 5         # theo dây đã nối trên board IMU (đã dò ngày 24/12)
PIN_SDA = 6
ADDRS = (0x68, 0x69)
EYE_MACS = ('84c7bbea24b4',)    # board gắn trên mắt (đổi ở đây nếu gắn ngược)
PERIOD_MS = 10
PIN_LED = 4         # vòng NeoPixel
LED_COUNT = 8
GREEN_MAX = 51      # 20% của 255
GREEN_MIN = 8       # đèn chỉ hướng lúc vừa bắt đầu nghiêng
TILT_FULL = 30.0    # nghiêng từ mức này trở lên thì đèn chỉ hướng sáng tối đa
RED, GREEN = (25, 0, 0), (0, GREEN_MAX, 0)
YELLOW = (25, 15, 0)                                       # đang đo lệch: đừng chạm
CAL_FILE = 'imucal.json'    # độ lệch gyro đã đo (số thô), giữ qua mất điện
LEVEL_FILE = 'imulevel.json' # ma trận bù độ nghiêng của chip (đo bằng trọng lực)
CAL_SAMPLES = 500           # 5 giây
STILL = 6 * 65.5            # dao động quá 6 độ/s coi như không đứng yên
TILT_MIN = 3.0      # nghiêng dưới mức này coi là phẳng (cả vòng xanh lá)
LED0_DEG = 180      # đèn số 0 nằm ở hướng nào, độ tính từ trục +X của IMU
LED_TURN = -1       # số đèn tăng ngược chiều kim đồng hồ: 1, cùng chiều: -1
SETUP = ((0x6B, 0x01), (0x1A, 0x02), (0x1B, 0x08), (0x1C, 0x00))   # bật, lọc 94 Hz, ±500 độ/s, ±2 g


def start(i2c, addr):
    try:
        for reg, val in SETUP:
            i2c.writeto_mem(addr, reg, bytes((val,)))
        return True
    except OSError:
        return False


def load_cal(path=None):
    try:
        with open(path or CAL_FILE) as f:
            return {int(k): v for k, v in json.load(f).items()}
    except (OSError, ValueError):
        return {}


def save_cal(table, path=None):
    with open(path or CAL_FILE, 'w') as f:
        json.dump({str(k): v for k, v in table.items()}, f)


def level_matrix(a):
    """Ma trận xoay đưa trọng lực đo được về đúng trục gần nhất. Trả về (ma trận, trục, độ nghiêng)."""
    n = sqrt(sum(v * v for v in a))
    v = [x / n for x in a]
    k = max(range(3), key=lambda i: abs(v[i]))
    t = [0, 0, 0]
    t[k] = 1 if v[k] > 0 else -1
    c = sum(v[i] * t[i] for i in range(3))
    x, y, z = (v[1] * t[2] - v[2] * t[1], v[2] * t[0] - v[0] * t[2], v[0] * t[1] - v[1] * t[0])
    K = ((0, -z, y), (z, 0, -x), (-y, x, 0))
    R = [[(i == j) + K[i][j] + sum(K[i][m] * K[m][j] for m in range(3)) / (1 + c)
          for j in range(3)] for i in range(3)]
    return R, ('+' if t[k] > 0 else '-') + 'xyz'[k], degrees(acos(min(1.0, c)))


def measure(i2c, addr):
    """Trung bình (gyro, gia tốc) khi đứng yên. None nếu board bị rung / đang xoay."""
    total, low, high = [0, 0, 0], [32767] * 3, [-32768] * 3
    acc = [0, 0, 0]
    for _ in range(CAL_SAMPLES):
        g = struct.unpack('>hhh', i2c.readfrom_mem(addr, 0x43, 6))
        a = struct.unpack('>hhh', i2c.readfrom_mem(addr, 0x3B, 6))
        for k in range(3):
            acc[k] += a[k]
            total[k] += g[k]
            low[k] = min(low[k], g[k])
            high[k] = max(high[k], g[k])
        sleep_ms(PERIOD_MS)
    if max(high[k] - low[k] for k in range(3)) > STILL:
        return None
    return [round(t / CAL_SAMPLES) for t in total], [t / CAL_SAMPLES for t in acc]


def calibrate(i2c, live, bias, level, write):
    for addr in sorted(live):
        res = measure(i2c, addr)
        if res is None:
            write('CAL LOI {:x}: board bi rung, giu yen roi thu lai\n'.format(addr))
            continue
        b, a = res
        bias[addr] = b
        save_cal(bias)
        level[addr], axis, angle = level_matrix(a)
        save_cal(level, LEVEL_FILE)
        write('CAL OK {:x} lech {} {} {} | trong luc {} nghieng {:.1f} do\n'.format(addr, b[0], b[1], b[2], axis, angle))


def tilt_led(a):
    """Gia tốc (chỉ lên trời) -> số đèn ở phía đang thấp. None nếu coi là phẳng."""
    x, y, z = a
    if sqrt(x * x + y * y) <= abs(z) * tan(radians(TILT_MIN)):
        return None
    return round((degrees(atan2(-y, -x)) - LED0_DEG) * LED_TURN * LED_COUNT / 360) % LED_COUNT


def dot_green(a):
    """Độ sáng đèn chỉ hướng theo độ nghiêng (làm tròn bậc 4 để đỡ ghi liên tục)."""
    x, y, z = a
    tilt = degrees(atan2(sqrt(x * x + y * y), z))
    k = max(0.0, min(1.0, (tilt - TILT_MIN) / (TILT_FULL - TILT_MIN)))
    return min(GREEN_MAX, GREEN_MIN + round(k * (GREEN_MAX - GREEN_MIN) / 4) * 4)


def read_up(i2c, addr, level, old):
    """Gia tốc đã bù nghiêng, lọc mượt."""
    try:
        a = struct.unpack('>hhh', i2c.readfrom_mem(addr, 0x3B, 6))
    except OSError:
        return old
    R = level.get(addr)
    if R:
        a = [R[i][0] * a[0] + R[i][1] * a[1] + R[i][2] * a[2] for i in range(3)]
    return [0.7 * old[i] + 0.3 * a[i] for i in range(3)] if old else list(a)


def sample(i2c, live, write, eye=False, bias={}, level={}):
    for addr in sorted(live):
        try:
            g = struct.unpack('>hhh', i2c.readfrom_mem(addr, 0x43, 6))
        except OSError:
            live.discard(addr)
            write('IMU {:x} mất kết nối\n'.format(addr))
            continue
        b = bias.get(addr, (0, 0, 0))
        g = [g[k] - b[k] for k in range(3)]
        R = level.get(addr)
        if R:
            g = [round(R[i][0] * g[0] + R[i][1] * g[1] + R[i][2] * g[2]) for i in range(3)]
        g = [max(-32768, min(32767, v)) for v in g]
        write('I {:x} {} {} {}\n'.format(0x69 if eye else addr, *g))


def main():
    i2c = I2C(0, scl=Pin(PIN_SCL), sda=Pin(PIN_SDA), freq=400000)
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    live = set()
    eye = ''.join('%02x' % b for b in unique_id()) in EYE_MACS
    ring = NeoPixel(Pin(PIN_LED, Pin.OUT), LED_COUNT)
    shown = None
    up, count = None, 0
    bias, line = load_cal(), ''
    level = load_cal(LEVEL_FILE)
    t = scan = ticks_ms()
    while True:
        now = ticks_ms()
        if ticks_diff(now, scan) >= 0:          # tìm IMU chưa chạy, mỗi giây 1 lần
            scan = ticks_add(now, 1000)
            for addr in ADDRS:
                if addr not in live and start(i2c, addr):
                    live.add(addr)
                    sys.stdout.write('IMU {:x} sẵn sàng\n'.format(addr))
            if not live:
                sys.stdout.write('Không thấy IMU nào (kiểm tra SCL/SDA/nguồn)\n')
        while poll.poll(0):                     # chỉ nhận lệnh CAL; 'Q' Pi gửi cho mọi cổng thì bỏ
            ch = sys.stdin.read(1)
            if ch not in '\r\n':
                line = (line + ch)[-8:]
                continue
            cmd, line = line, ''
            if cmd == 'CAL':
                ring.fill(YELLOW)
                ring.write()
                shown = None
                calibrate(i2c, live, bias, level, sys.stdout.write)
        sample(i2c, live, sys.stdout.write, eye, bias, level)
        count += 1
        if live and count % 5 == 0:             # hướng nghiêng: 20 lần/s là đủ
            up = read_up(i2c, min(live), level, up)
        led = tilt_led(up) if up else None
        state = (RED, None) if not live else (GREEN, None) if led is None else ((0, dot_green(up), 0), led)
        if state != shown:                      # chỉ ghi khi đổi màu / đổi đèn
            color, one = state
            if one is None:
                ring.fill(color)
            else:
                ring.fill((0, 0, 0))
                ring[one] = color
            ring.write()
            shown = state
        t = ticks_add(t, PERIOD_MS)
        wait = ticks_diff(t, ticks_ms())
        if wait > 0:
            sleep_ms(wait)
        else:
            t = ticks_ms()


if __name__ == '__main__':
    main()
