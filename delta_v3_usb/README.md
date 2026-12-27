# Delta Eyes V3 - USB trực tiếp + VOR trên Pi 5

Dựa trên V3 (commit 6404e6b). Không còn board master và ESP-NOW.

```
2x MPU6050 --I2C--> ESP32-C3 (node IMU) --USB--> Pi 5 (vor_node: VOR + động học) --USB x3 (hoặc x6)--> node ESP32-C3 --> motor + AS5600
```

| Thư mục | Nội dung |
|---|---|
| `firmware/` | `node3.py`, `proto3.py` giữ nguyên V3; `node_usb.py`, `imu_node.py` mới |
| `ros2_ws/src/delta_eye_v3/` | Gói ROS 2 thay cho master |
| `test/` | Giả lập: `python3 -B test/test_usb.py`, `python3 -B test/test_imu.py`, `./test/test_dieu_khien.sh` |

## 1. Nạp node
Bộ robot 2 (V4) dùng `node4.py`, `proto4.py` (lấy từ board); `flash_nodes.sh` tự chọn theo MAC.
Cách nhanh trên Pi (cắm node qua USB/hub, dừng vor_node trước): `./flash_nodes.sh` (có sao lưu vào `backup/`).
Hoặc nạp tay bằng Thonny:

Mỗi board cần 3 file: `node3.py`, `proto3.py`, và `node_usb.py` **đổi tên thành `main.py`** (dùng Thonny).
Trước khi nạp, lưu lại `main.py` cũ để quay về ESP-NOW nếu cần. Đóng Thonny trước khi chạy trên Pi.
Số node lấy theo MAC trong `proto3.py`, nên cắm cổng USB nào cũng được.

## 2. Node IMU và nối dây
Một ESP32-C3 riêng (đã nạp MicroPython), cắm vào cùng hub USB.

| MPU6050 | Nối vào C3 |
|---|---|
| VCC, GND | 3V3, GND |
| SCL, SDA | IO5, IO6 (đổi `PIN_SCL`, `PIN_SDA` trong `firmware/imu_node.py` nếu nối chân khác) |
| AD0 | GND |

Hai cách: 1 board đọc 2 IMU (IMU mắt nối AD0 -> 3V3), hoặc mỗi board 1 IMU (đang dùng):
MAC của board trên mắt khai trong `EYE_MACS` của `firmware/imu_node.py`.
Hiện tại: khung = `58:2B:D3:01:E2:E0`, mắt = `84:C7:BB:EA:24:B4`.

Nạp: `ls /dev/ttyACM*` trước và sau khi cắm để biết cổng của board IMU, rồi `./flash_nodes.sh imu /dev/ttyACMx`.
Script từ chối board có MAC là node động cơ hoặc master.

Đo lệch gyro và lưu vào ESP32 (`imucal.json`): tắt vor_node, để yên IMU, chạy
`~/.mpremote-venv/bin/python -B test/calib_imu.py`. Đèn vàng = đang đo. Đặt phẳng: đo cả độ nghiêng của chip bằng trọng lực (`imulevel.json`).

IMU khung dùng cho VOR (`/head/gyro`); IMU mắt chỉ phát ra `/eye/gyro` để đo.
Motor cấp 12 V riêng như cũ.

## 3. Chạy
`Dockerfile` cần image nền tên `ros2-jazzy`. Máy chưa có thì tạo một lần:
`docker pull ros:jazzy-ros-base && docker tag ros:jazzy-ros-base ros2-jazzy`

```bash
sudo ~/delta_v3_usb/run.sh
# trong container:
colcon build && source install/setup.bash
ros2 launch delta_eye_v3 vor.launch.py       # giữ yên 2 giây đầu để đo lệch gyro
```
Terminal thứ hai: `sudo docker exec -it delta-v3 bash`

## 4. Lần đầu (mỗi lệnh ở terminal thứ hai)
```bash
ros2 topic echo --once /eye/status                       # thấy đủ node
ros2 service call /eye/home std_srvs/srv/Trigger         # motor chuyển động
ros2 topic pub --once /eye/jog std_msgs/msg/Float32MultiArray "{data: [12.8, 12.8, 12.8]}"
# chỉnh 3 số đến khi mắt nhìn thẳng, rồi:
ros2 service call /eye/calib std_srvs/srv/Trigger
ros2 topic pub --once /eye/gaze geometry_msgs/msg/Vector3 "{x: 0.0, y: 5.0, z: 0.0}"
```
Nếu đã calib bằng master: chép `neutral3.txt` vào `ros2_ws/`.

### Điều khiển bằng bàn phím
```bash
bash ~/ros2_ws/1_chay_mat.sh      # terminal 1 trong container
bash ~/ros2_ws/2_dieu_khien.sh    # terminal 2 trong container
```
Gõ `h` (home), đợi xong, gõ `x` (về giữa), rồi `w` `a` `s` `d`. Lệnh nào không chạy được thì chương trình in lý do.
Sau khi mất home hoặc có lỗi phải gõ `x` lại rồi mới nhìn các hướng được.
`x` luôn đưa cả 3 motor về `GIUA` = 12.8 độ, không đọc `neutral3.txt`; nếu calib ra số khác thì sửa `GIUA` trong `dieu_khien.py`.

## 5. Bật VOR
```bash
ros2 service call /eye/vor std_srvs/srv/SetBool "{data: true}"
ros2 service call /eye/stop std_srvs/srv/Trigger         # dừng và tắt VOR
```
Lắc **chậm, biên độ nhỏ** trước. Nếu mắt quay cùng chiều hoặc sai trục, sửa `imu_axes` trong `config/vor.yaml`.

Tốc độ: mặc định node chỉ ~32 độ/s, gia tốc ~96 độ/s², nên chỉ theo được khoảng 0,5 Hz ở ±10 độ.
Tăng dần `maxhz`, `accel` trong `vor.yaml` (được lưu vào node), dừng nếu motor rít hoặc khựng.

Ghi dữ liệu: `ros2 bag record /head/gyro /eye/target /eye/status`

## Khác V3 gốc
- Chưa có quy tụ (`verg`, `dist`), `az_offset` từng mắt, tự home khi khởi động, tự home lại.
- Lỗi bất kỳ -> dừng tất cả; `/eye/clear` rồi `/eye/home` nếu cần.

## Chưa kiểm chứng
Đã chạy trên Pi thật: build trong ROS 2, `vor_node` nhận đủ 3 node (đã home, encoder tốt).
`dieu_khien.py` mới chạy với ROS 2 thật và robot giả (`./test/test_dieu_khien.sh`), **chưa chạy trên robot thật**:
- Chiều `w` `a` `s` `d` có đúng lên / trái / xuống / phải không. Sai thì đổi số trong `HUONG`.
- Mắt có nhìn thẳng ở 12.8 độ không, 5 độ mỗi hướng có chạm cơ khí không.
- Home thật mất bao lâu.

Riêng việc đọc USB trên node có thể làm xung STEP lệch nhịp khi nhận lệnh liên tục.
