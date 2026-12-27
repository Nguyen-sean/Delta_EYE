# Chạy TRONG container: build rồi bật vor_node
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws && colcon build --packages-select delta_eye_v3 || exit 1
source install/setup.bash
ros2 launch delta_eye_v3 vor.launch.py
