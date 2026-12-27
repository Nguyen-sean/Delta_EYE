"""Điều khiển mắt bằng bàn phím. Chỉ gửi lệnh qua ROS, vor_node mới là nơi chạy motor."""
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger

GOC = 5.0       # mắt nghiêng bao nhiêu độ mỗi hướng
GIUA = 12.8     # góc motor khi mắt nhìn thẳng

# phím -> hướng (độ). Nếu chạy ngược hướng thì đổi các số ở đây.
HUONG = {'d': 0.0, 'w': 90.0, 'a': 180.0, 's': 270.0}

MENU = 'h = home | x = về giữa | w/s = lên/xuống | a/d = trái/phải | q = thoát  (gõ rồi Enter)'


def main():
    rclpy.init()
    node = Node('dieu_khien')
    nhin = node.create_publisher(Vector3, 'eye/gaze', 10)
    jog = node.create_publisher(Float32MultiArray, 'eye/jog', 10)
    home = node.create_client(Trigger, 'eye/home')
    da_ve_giua = False
    print(MENU)
    try:
        while True:
            phim = input('> ').strip().lower()
            if phim == 'q':
                break
            elif phim == 'h':
                if not home.wait_for_service(timeout_sec=3.0):
                    print('Chưa thấy vor_node. Chạy 1_chay_mat.sh trước.')
                    continue
                kq = home.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, kq, timeout_sec=5.0)
                print(kq.result().message if kq.done() else 'không có trả lời')
                print('Đợi khoảng 5 giây cho home xong rồi gõ x')
                da_ve_giua = False
            elif phim == 'x':
                jog.publish(Float32MultiArray(data=[GIUA, GIUA, GIUA]))
                da_ve_giua = True
            elif phim in HUONG:
                if da_ve_giua:
                    nhin.publish(Vector3(x=HUONG[phim], y=GOC, z=0.0))
                else:
                    print('Gõ h rồi x trước đã')
            else:
                print(MENU)
    except (KeyboardInterrupt, EOFError):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
