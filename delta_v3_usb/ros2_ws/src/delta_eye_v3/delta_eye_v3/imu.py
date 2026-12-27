"""Gyro từ node IMU (imu_node.py) qua USB. Rig đọc cổng và gọi feed()."""
import time

FRAME, EYE = 0x68, 0x69     # IMU trên khung / trên mắt
SCALE = 65.5                # số thô trên 1 độ/s (±500 độ/s)
STALE_S = 0.1


class UsbImu:
    def __init__(self, samples=200, clock=time.monotonic):
        self.samples, self.clock = samples, clock
        self.bias = None
        self.buf = []
        self.last = (0.0, 0.0, 0.0)
        self.t = -1e9

    def feed(self, raw):
        """Nhận 1 mẫu thô. 2 giây đầu đứng yên dùng để đo độ lệch gyro."""
        self.last = tuple(v / SCALE for v in raw)
        self.t = self.clock()
        if self.bias is None:
            self.buf.append(self.last)
            if len(self.buf) >= self.samples:
                cols = list(zip(*self.buf))
                if all(max(c) - min(c) <= 6.0 for c in cols):
                    self.bias = tuple(sum(c) / len(c) for c in cols)
                self.buf = []                   # bị rung -> đo lại

    def read(self):
        """Độ/giây đã trừ lệch. None nếu chưa đo lệch xong hoặc mất tín hiệu."""
        if self.bias is None or self.clock() - self.t > STALE_S:
            return None
        return tuple(v - b for v, b in zip(self.last, self.bias))
