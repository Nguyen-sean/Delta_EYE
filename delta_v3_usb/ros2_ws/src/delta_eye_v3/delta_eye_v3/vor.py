"""VOR: tốc độ quay của đầu (gyro) -> hướng nhìn bù (az, tilt, twist)."""
import math


class Vor:
    def __init__(self, gain=1.0, leak_s=3.0, max_tilt=10.0, max_twist=10.0, axes=('x', 'y', 'z')):
        self.gain, self.leak_s = gain, leak_s
        self.max_tilt, self.max_twist = max_tilt, max_twist
        # axes: trục IMU nào ứng với x, y, z của mắt (z = hướng nhìn thẳng), vd ('-y', 'x', 'z')
        self.axes = [('xyz'.index(a[-1]), -1.0 if a.startswith('-') else 1.0) for a in axes]
        self.reset()

    def reset(self):
        self.r = [0.0, 0.0, 0.0]        # góc đầu (độ) quanh x, y, z

    def update(self, gyro, dt):
        """gyro: (x, y, z) độ/giây theo trục IMU. Trả về (az, tilt, twist)."""
        k = math.exp(-dt / self.leak_s) if self.leak_s > 0 else 1.0
        for i, (src, s) in enumerate(self.axes):
            self.r[i] = max(-30.0, min(30.0, self.r[i] * k + s * gyro[src] * dt))
        return self.gaze()

    def gaze(self):
        ex, ey, ez = (-self.gain * v for v in self.r)     # mắt quay ngược đầu
        tilt = min(math.hypot(ex, ey), self.max_tilt)
        az = math.degrees(math.atan2(-ex, ey)) % 360.0    # trục nghiêng = (-sin az, cos az, 0)
        twist = max(-self.max_twist, min(self.max_twist, ez))
        return az, tilt, twist
