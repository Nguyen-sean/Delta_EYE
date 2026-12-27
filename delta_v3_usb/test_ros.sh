#!/bin/bash
# Kiểm nghiệm gói ROS 2 với phần cứng thật, không quay motor. Chạy:  sudo ./test_ros.sh
cd "$(dirname "$(readlink -f "$0")")" || exit 1
{
  docker build -t delta-v3 . && docker run --rm --name delta-v3-test --network host --privileged -v /dev:/dev \
    --group-add "$(getent group dialout | cut -d: -f3)" --group-add "$(getent group plugdev | cut -d: -f3)" \
    -v "$PWD/ros2_ws:/home/ubuntu/ros2_ws" delta-v3 bash /home/ubuntu/ros2_ws/kiem_tra.sh
  echo "mã thoát: $?"
} 2>&1 | tee test/ros_ket_qua.log
