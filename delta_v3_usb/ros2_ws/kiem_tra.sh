#!/bin/bash
# Chạy TRONG container (do test_ros.sh gọi). Không gửi lệnh quay motor.
cd /home/ubuntu/ros2_ws || exit 1
source /opt/ros/jazzy/setup.bash
export PYTHONUNBUFFERED=1
echo "=== 1. colcon build"; colcon build --packages-select delta_eye_v3 2>&1 || exit 1
source install/setup.bash
set -m                  # để ros2 launch nhận được SIGINT lúc dọn
echo "=== 2. chạy vor_node (giữ yên khung và 2 IMU)"
ros2 launch delta_eye_v3 vor.launch.py > /tmp/vor.log 2>&1 &
pid=$!
set +m
sleep 10
echo "=== 3. node và topic"; ros2 node list; ros2 topic list | grep -E 'eye|head'
echo "=== 4. /eye/status"; timeout 10 ros2 topic echo --once --full-length /eye/status
echo "=== 5. tần số IMU khung"; timeout 8 ros2 topic hz /head/gyro 2>&1 | tail -3
echo "=== 6. tần số IMU mắt";   timeout 8 ros2 topic hz /eye/gyro 2>&1 | tail -3
echo "=== 7. gyro khung / mắt"; timeout 8 ros2 topic echo --once /head/gyro; timeout 8 ros2 topic echo --once /eye/gyro
if [ ! -f neutral3.txt ]; then
    echo "=== 8. bật VOR khi chưa calib: PHẢI bị từ chối"
    timeout 15 ros2 service call /eye/vor std_srvs/srv/SetBool "{data: true}"
fi
echo "=== 9. dịch vụ stop"; timeout 15 ros2 service call /eye/stop std_srvs/srv/Trigger
kill -INT -- -$pid; sleep 3; kill -KILL -- -$pid 2>/dev/null
echo "=== 10. log của vor_node"; cat /tmp/vor.log
echo "=== XONG"
