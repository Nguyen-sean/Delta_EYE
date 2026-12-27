# delta_eye_bridge

Cầu nối ROS 2 (Jazzy, Ubuntu 24.04, Pi 5) tới master ESP32 của Delta Eyes, firmware v1
(https://github.com/Nguyen-sean/Delta_EYE, `firmware/master.py`).

```
/eye/gaze (Vector3: x=az, y=tilt, z=twist, độ) → eye_bridge → "look az tilt twist ms" → USB → master → ESP-NOW → 3 node
```

## Cài và build (trên Pi 5)

```bash
sudo apt install -y python3-serial
sudo cp udev/99-delta-eye.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG dialout $USER     # đăng nhập lại
cd ~/ros2_ws && colcon build --packages-select delta_eye_bridge
source install/setup.bash
ros2 launch delta_eye_bridge eye_bridge.launch.py
```

Copy thư mục `ros2_ws/src/delta_eye_bridge` vào `~/ros2_ws/src/` trên Pi trước khi build.

## Thử

```bash
ros2 topic echo /eye/ready
ros2 topic pub -r 5 /eye/gaze geometry_msgs/msg/Vector3 "{x: 90.0, y: 8.0, z: 0.0}"
ros2 service call /eye/home std_srvs/srv/Trigger
ros2 topic pub --once /eye/cmd std_msgs/msg/String "{data: 'status'}"
```

## Hành vi

- Mở cổng với `dtr=False, rts=False` để không reset board.
- Khi khởi động (`auto_ready: true`): gửi `status`, `clear` nếu lỗi, `home` nếu chưa home. `/eye/ready` = true khi
  đủ 3 node online, đã home, không lỗi. Chưa ready thì `look` bị bỏ qua.
- Gửi `look` tối đa `max_rate_hz` (mặc định 10, master giới hạn 15), có deadband, tilt kẹp trong [0, `max_tilt`].
- Master không có heartbeat từ PC. Node này không tự dừng robot nếu `/eye/gaze` ngừng, robot giữ hướng cuối.
- Mất cổng serial thì tự kết nối lại mỗi 2 giây. Khi tắt node, gửi `look 0 0 0 800` để về giữa.
- `/eye/cmd` chỉ nhận lệnh trong whitelist (status, home, stop, clear, release, enable, calib, cfg, ik, range,
  speed, blink, help, move, goto).

## Chưa kiểm chứng

Viết dựa trên mã nguồn đọc từ GitHub, chưa chạy với phần cứng. Cần kiểm tra khi thử thật:
- Định dạng dòng `STAT n<i> ...` (regex trong `eye_bridge_node.py`) và giá trị `fault=` trong dòng `STAT fault=...`.
- Trạng thái "ready" có đúng không bằng `ros2 topic echo /eye/status`.
- `idVendor/idProduct` trong udev rule phải đúng với board master của bạn.
