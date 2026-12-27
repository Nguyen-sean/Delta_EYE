"""Node ROS 2: IMU -> VOR -> 3 (hoặc 6) node động cơ qua USB."""
import json
import signal

import rclpy
from geometry_msgs.msg import Vector3, Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, String
from std_srvs.srv import SetBool, Trigger

from .imu import EYE, FRAME, UsbImu
from .rig import EYES, Rig
from .vor import Vor


class VorNode(Node):
    def __init__(self):
        super().__init__('vor_node')
        d = self.declare_parameter
        get = lambda name, default: d(name, default).value
        self.rig = Rig(eyes=get('eyes', [1]), neutral_file=get('neutral_file', '~/neutral3.txt'),
                       motor_sign=get('motor_sign', [1, 1, 1, 1, 1, 1]),
                       deadband_deg=get('deadband_deg', 0.05), log=self.get_logger().info)
        self.vor = Vor(get('gain', 1.0), get('leak_s', 3.0), get('max_tilt', 10.0),
                       get('max_twist', 10.0), get('imu_axes', ['x', 'y', 'z']))
        self.speed = (get('maxhz', 0), get('accel', 0))
        self.speed_sent = False
        self.vor_on = False
        self.last_t = None
        rate = get('imu_hz', 100.0)
        self.imus = {FRAME: UsbImu(), EYE: UsbImu()}
        self.imu = self.imus[FRAME]
        self.rig.on_imu = self.on_imu
        self.get_logger().info('Giữ yên khung 2 giây để đo lệch gyro')

        self.pub_gyro = self.create_publisher(Vector3Stamped, 'head/gyro', 10)
        self.pub_eye_gyro = self.create_publisher(Vector3Stamped, 'eye/gyro', 10)
        self.pub_target = self.create_publisher(Vector3, 'eye/target', 10)
        self.pub_ready = self.create_publisher(Bool, 'eye/ready', 10)
        self.pub_status = self.create_publisher(String, 'eye/status', 10)
        self.create_subscription(Vector3, 'eye/gaze', self.on_gaze, 10)
        self.create_subscription(Float32MultiArray, 'eye/jog', self.on_jog, 10)
        for name, fn in (('home', self.rig.home), ('clear', self.rig.clear),
                         ('calib', self.rig.calib), ('stop', self.stop)):
            self.create_service(Trigger, 'eye/' + name, lambda q, r, f=fn: self.trigger(f, r))
        self.create_service(SetBool, 'eye/vor', self.on_vor)
        self.create_timer(0.005, self.rig.service)
        self.create_timer(1.0 / rate, self.step)
        self.create_timer(0.5, self.report)

    def trigger(self, fn, response):
        why = fn()
        response.success, response.message = why is None, why or 'OK'
        return response

    def stop(self):
        self.vor_on = False
        self.rig.stop()

    def on_vor(self, request, response):
        why = None
        if request.data:
            why = 'IMU chưa sẵn sàng' if self.imu.read() is None else self.rig.why_not_ready()
            if why is None:
                why = self.rig.look(0.0, 0.0, 0.0, 500)     # kiểm tra calib + về giữa
        self.vor_on = request.data and why is None
        self.vor.reset()
        response.success, response.message = why is None, why or 'OK'
        return response

    def warn(self, why):
        if why:
            self.get_logger().warn(why, throttle_duration_sec=2.0)

    def on_gaze(self, msg):
        if not self.vor_on:
            self.warn(self.rig.look(msg.x, msg.y, msg.z, 300))

    def on_jog(self, msg):
        ids = [i for e in self.rig.eyes for i in EYES[e]]
        if not self.vor_on and len(msg.data) == len(ids):
            self.warn(self.rig.move(dict(zip(ids, msg.data)), 1000))
        else:
            self.warn('jog cần {} số và VOR phải tắt'.format(len(ids)))

    def on_imu(self, addr, raw):
        imu = self.imus.get(addr)
        if imu is None:
            return
        imu.feed(raw)
        g = imu.read()
        if g is not None:
            msg = Vector3Stamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.vector.x, msg.vector.y, msg.vector.z = g
            (self.pub_gyro if addr == FRAME else self.pub_eye_gyro).publish(msg)

    def step(self):
        now = self.get_clock().now()
        dt = 0.0 if self.last_t is None else (now - self.last_t).nanoseconds / 1e9
        self.last_t = now
        g = self.imu.read()
        if g is None:
            if self.vor_on:
                self.vor_on = False
                self.rig.stop()
                self.warn('Mất tín hiệu IMU -> tắt VOR')
            return
        if not self.vor_on:
            return
        if self.rig.fault:
            self.vor_on = False
            return
        az, tilt, twist = self.vor.update(g, min(dt, 0.05))
        self.pub_target.publish(Vector3(x=az, y=tilt, z=twist))
        self.warn(self.rig.look(az, tilt, twist))

    def report(self):
        if not self.speed_sent and any(self.speed) and self.rig.why_not_ready(False) is None:
            self.rig.set_speed(*self.speed)
            self.speed_sent = True
        st = self.rig.status()
        self.pub_ready.publish(Bool(data=st['ready']))
        self.pub_status.publish(String(data=json.dumps(st, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = VorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # ros2 launch gửi SIGINT lần 2: đừng cắt ngang lúc dừng motor
        node.rig.stop()         # không publish gì sau khi ROS đã tắt
        node.destroy_node()
        rclpy.try_shutdown()
