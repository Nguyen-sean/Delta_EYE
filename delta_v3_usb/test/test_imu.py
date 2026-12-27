"""Node IMU (I2C giả) -> Rig -> UsbImu. Chạy: python3 -B test/test_imu.py"""
import os, struct, sys, time, types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'firmware'), os.path.join(ROOT, 'ros2_ws/src/delta_eye_v3')]
sys.modules['machine'] = types.SimpleNamespace(Pin=None, I2C=None, unique_id=None)
for name in ('sleep_ms', 'ticks_ms', 'ticks_add', 'ticks_diff'):
    setattr(time, name, None)
sys.modules['neopixel'] = types.SimpleNamespace(NeoPixel=None)
import imu_node                                   # noqa: E402
from delta_eye_v3 import imu, rig as R            # noqa: E402


class FakeI2C:
    dead = set()
    g = {0x68: (655, -131, 0), 0x69: (10, 20, 30)}
    acc = (0, 0, 16384)

    def writeto_mem(self, a, r, v):
        if a in self.dead:
            raise OSError

    def readfrom_mem(self, a, r, n):
        if a in self.dead:
            raise OSError
        return struct.pack('>hhh', *(self.acc if r == 0x3B else self.g[a]))


now = [0.0]
sensors = {a: imu.UsbImu(samples=5, clock=lambda: now[0]) for a in (0x68, 0x69)}
logs = []
rig = R.Rig(neutral_file='/nonexistent', log=logs.append, list_ports=lambda: [])
rig.on_imu = lambda a, g: sensors[a].feed(g)
i2c, live = FakeI2C(), {a for a in (0x68, 0x69) if imu_node.start(FakeI2C(), a)}


def tick(n=1):
    for _ in range(n):
        out = []
        imu_node.sample(i2c, live, out.append)
        for line in out:
            rig._line(R.Link('x', None), line.strip(), now[0])
        now[0] += 0.01


errors = 0


def check(name, ok):
    global errors
    errors += not ok
    print('OK ' if ok else 'SAI', name)


check('chưa đo lệch xong thì chưa có dữ liệu', sensors[0x68].read() is None)
tick(5)
check('đứng yên: đọc ra 0', sensors[0x68].read() == (0.0, 0.0, 0.0))
FakeI2C.g[0x68] = (655 + 655, -131, 0)
tick()
check('quay 10 độ/s đọc ra 10', abs(sensors[0x68].read()[0] - 10) < 1e-6)
check('dòng IMU không lọt vào log', not logs)
FakeI2C.dead = {0x68}
tick(20)
check('mất IMU khung -> None', sensors[0x68].read() is None)
check('IMU mắt vẫn chạy', sensors[0x69].read() is not None)
rig._line(R.Link('x', None), 'I 68 1 2', 0)
check('dòng hỏng bị bỏ qua', True)
out = []
imu_node.sample(i2c, {0x69}, out.append)
FakeI2C.dead = set()
out = []
imu_node.sample(i2c, {0x68}, out.append, True)
check('board mắt gửi nhãn 69', out[0].startswith('I 69 '))
imu_node.sleep_ms = lambda ms: None
imu_node.CAL_FILE = '/tmp/_imucal_test.json'
FakeI2C.g[0x68] = (131, -66, 7)
bias, msgs = {}, []
imu_node.LEVEL_FILE = '/tmp/_imulevel_test.json'
imu_node.calibrate(i2c, {0x68}, bias, {}, msgs.append)
check('đo lệch và lưu file', msgs[0].startswith('CAL OK') and imu_node.load_cal() == {0x68: [131, -66, 7]})
out = []
imu_node.sample(i2c, {0x68}, out.append, False, imu_node.load_cal())
check('dữ liệu gửi đã trừ lệch', out[0].strip() == 'I 68 0 0 0')
os.remove(imu_node.CAL_FILE)
os.remove(imu_node.LEVEL_FILE)
for a in ((1000, -2000, 16000), (300, 500, -16000), (16000, 3000, 1000)):
    M, axis, angle = imu_node.level_matrix(a)
    out = [sum(M[i][j] * a[j] for j in range(3)) / sum(v * v for v in a) ** 0.5 for i in range(3)]
    k = 'xyz'.index(axis[1])
    check('bù nghiêng đưa trọng lực về ' + axis, abs(abs(out[k]) - 1) < 1e-9 and (out[k] > 0) == (axis[0] == '+'))
check('phẳng: không chọn đèn', imu_node.tilt_led((100, 0, 16384)) is None)
check('+X thấp -> đèn 4', imu_node.tilt_led((-3000, 0, 16000)) == 4)
check('-X thấp -> đèn 0', imu_node.tilt_led((3000, 0, 16000)) == 0)
check('+Y thấp -> đèn 2', imu_node.tilt_led((0, -3000, 16000)) == 2)
levels = [imu_node.dot_green((s, 0, c)) for s, c in ((0.06, 1), (0.27, 1), (0.6, 1), (1, 0))]
check('sáng dần theo độ nghiêng, tối đa 20%', levels == sorted(levels) and levels[0] == 8 and levels[-1] == 51)
print('LỖI:', errors)
sys.exit(errors > 0)
