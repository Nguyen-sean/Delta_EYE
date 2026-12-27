#!/bin/bash
# Dùng: sudo ./run.sh   (mở terminal trong container, thấy các cổng USB của Pi)
cd "$(dirname "$(readlink -f "$0")")" || exit 1
docker build -t delta-v3 . || exit 1
exec docker run --rm -it --name delta-v3 --network host --privileged -v /dev:/dev \
  --group-add "$(getent group dialout | cut -d: -f3)" --group-add "$(getent group plugdev | cut -d: -f3)" \
  -v "$PWD/ros2_ws:/home/ubuntu/ros2_ws" delta-v3 bash
