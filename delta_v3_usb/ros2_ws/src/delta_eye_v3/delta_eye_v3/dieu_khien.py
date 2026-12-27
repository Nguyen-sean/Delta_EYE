"""Điều khiển mắt bằng bàn phím. Chỉ gửi lệnh qua ROS, vor_node mới là nơi chạy motor."""
import json
import threading
import time

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger

GOC = 5.0       # mắt nghiêng bao nhiêu độ mỗi hướng
GIUA = 12.8     # góc motor khi mắt nhìn thẳng

# phím -> hướng (độ). Nếu chạy ngược hướng thì đổi các số ở đây.
HUONG = {'d': 0.0, 'w': 90.0, 'a': 180.0, 's': 270.0}

MENU = 'h = home | x = về giữa | w/s = lên/xuống | a/d = trái/phải | q = thoát  (gõ rồi Enter)'


class DieuKhien(Node):
    def __init__(self):
        super().__init__('dieu_khien')
        self.nhin = self.create_publisher(Vector3, 'eye/gaze', 10)
        self.jog = self.create_publisher(Float32MultiArray, 'eye/jog', 10)
        self.home = self.create_client(Trigger, 'eye/home')
        self.create_subscription(String, 'eye/status', self.on_status, 10)
        self.st, self.t_st = None, 0.0      # trạng thái mới nhất từ vor_node (2 lần/giây)
        self.da_ve_giua = False

    def on_status(self, msg):
        self.st, self.t_st = json.loads(msg.data), time.monotonic()
        if not self.st['ready']:            # mất home / lỗi -> phải gõ x lại
            self.da_ve_giua = False

    def vi_sao_chua_chay_duoc(self):
        """None nếu robot sẵn sàng nhận lệnh quay."""
        st = self.st
        if st is None or time.monotonic() - self.t_st > 1.5:
            self.da_ve_giua = False
            return 'Chưa thấy vor_node. Chạy 1_chay_mat.sh trước.'
        if st['ready']:
            return None
        if st['fault']:
            return ('Robot báo lỗi: {}. Xử lý xong thì chạy:\n'
                    '  ros2 service call /eye/clear std_srvs/srv/Trigger').format(st['fault'])
        for i, n in st['nodes'].items():
            if n['state'] is None:
                return 'n{} chưa kết nối'.format(i)
            if n['state'] == 'HOMING':
                return 'n{} đang home, đợi xong rồi gõ x'.format(i)
            if not n['homed']:
                return 'n{} chưa home, gõ h trước'.format(i)
        return 'Robot chưa sẵn sàng, thử lại sau'

    def lenh_home(self):
        if not self.home.wait_for_service(timeout_sec=3.0):
            return 'Chưa thấy vor_node. Chạy 1_chay_mat.sh trước.'
        self.da_ve_giua = False
        kq = self.home.call_async(Trigger.Request())
        het_gio = time.monotonic() + 5.0
        while not kq.done():
            if time.monotonic() > het_gio:
                return 'không có trả lời'
            time.sleep(0.02)
        if not kq.result().success:
            return 'Không home được: ' + kq.result().message
        self.st = None                      # bỏ trạng thái cũ (trước khi home)
        return 'OK. Đợi khoảng 5 giây cho home xong rồi gõ x'

    def xu_ly(self, phim):
        """Làm theo phím, trả về dòng cần in (None nếu đã gửi lệnh quay)."""
        if phim == 'h':
            return self.lenh_home()
        if phim != 'x' and phim not in HUONG:
            return MENU
        why = self.vi_sao_chua_chay_duoc()
        if why:
            return why
        if phim == 'x':
            self.jog.publish(Float32MultiArray(data=[GIUA] * len(self.st['nodes'])))
            self.da_ve_giua = True
        elif self.da_ve_giua:
            self.nhin.publish(Vector3(x=HUONG[phim], y=GOC, z=0.0))
        else:
            return 'Gõ x để về giữa trước đã'
        return None


def main():
    rclpy.init()
    node = DieuKhien()
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    def nghe():                             # nhận trạng thái trong lúc input() đang chờ phím
        try:
            ex.spin()
        except ExternalShutdownException:
            pass

    luong = threading.Thread(target=nghe, daemon=True)
    luong.start()
    print(MENU)
    try:
        while True:
            phim = input('> ').strip().lower()
            if phim == 'q':
                break
            tra_loi = node.xu_ly(phim)
            if tra_loi:
                print(tra_loi)
    except (KeyboardInterrupt, EOFError):
        pass
    ex.shutdown()
    luong.join(timeout=2.0)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
