#!/bin/bash
# Test dieu_khien.py với ROS 2 thật và robot giả. Chạy trên máy nào có Docker:  ./test/test_dieu_khien.sh
# An toàn khi robot đang cắm: container KHÔNG có mạng, KHÔNG thấy /dev của máy nên không chạm tới motor.
# Cần image nền "ros2-jazzy" như run.sh. Máy chưa có:
#   docker pull ros:jazzy-ros-base && docker tag ros:jazzy-ros-base ros2-jazzy
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
docker build -q -t delta-v3 . || exit 1
exec docker run --rm --network none --user root -e HOME=/home/ubuntu -v "$PWD:/src:ro" delta-v3 bash -c '
    mkdir -p /tmp/v3 ~/ros2_ws && cp -r /src/firmware /src/test /tmp/v3/ &&
    cp -r /src/ros2_ws/src /src/ros2_ws/*.sh /src/ros2_ws/neutral3.txt ~/ros2_ws/ &&
    python3 -B /tmp/v3/test/test_dieu_khien.py'
