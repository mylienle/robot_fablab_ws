# Robot Fablab Workspace

ROS 2 (Humble) colcon workspace cho robot di động trong nhà tại Fab Lab.

## Cấu trúc packages

| Package | Vai trò |
|---------|---------|
| `utils` | Custom messages (`waypoints`, `cmd_vel`, `pose_robot`) |
| `cmd_vel` | CAN driver, wheel odometry, điều khiển động cơ |
| `guidance_node` | Điều hướng waypoint (LOS + PID) |
| `mqtt_bridge` | Script Python publish MQTT (velocity, location, telemetry...) |
| `publish_mqtt` | Node C++ publish pose/velocity lên MQTT |
| `subscribe_mqtt` | Nhận waypoint/xoay từ MQTT → ROS |
| `robot_fablab` | URDF, maps, Gazebo worlds, EKF config |
| `launch_manager` | Launch file tổng hợp hệ thống |
| `slam` | Cartographer mapping (launch + config) |
| `obstacle_detection` | Phát hiện vật cản từ LiDAR |
| `camera` | Camera web server |

## Dependencies bên ngoài

```bash
# ROS 2 Humble packages
sudo apt install ros-humble-robot-localization ros-humble-nav2-amcl \
  ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
  ros-humble-cartographer-ros ros-humble-tf-transformations

# Python MQTT
sudo apt install python3-paho-mqtt python3-serial python3-yaml

# LiDAR driver ROS 2 (thay cho rplidar_ros ROS1)
cd src && git clone https://github.com/Slamtec/sllidar_ros2.git

# IMU driver (clone vào src/)
cd src && git clone https://github.com/tu-darmstadt-ros-pkg/ros-imu-bno055.git
# Cần port sang ROS2 hoặc dùng driver ROS2 tương đương
```

## Build

```bash
cd ~/robot_fablab_ws
colcon build --symlink-install
source install/setup.bash
```

## Chạy

```bash
# Vận hành chính (cần robot thật + sllidar_ros2)
ros2 launch launch_manager amcl_localization.launch.py

# Dev trên WSL / không có robot — guidance + map + fake pose
ros2 launch launch_manager sim_dev.launch.py

# Tắt RViz nếu WSL không có GUI
ros2 launch launch_manager sim_dev.launch.py rviz:=false

# Chỉ guidance (debug)
ros2 launch launch_manager navi.launch.py

# Mapping với Cartographer (cần robot)
ros2 launch slam slam_mapping.launch

# Xem topic
ros2 topic echo /Cmd_vel
```

## Chạy trên WSL (không có robot)

1. Copy workspace vào WSL, ví dụ `~/robot_fablab_ws`
2. Cài ROS 2 Humble
3. Build và chạy sim:

```bash
cd ~/robot_fablab_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch launch_manager sim_dev.launch.py
```

Sim này chạy `guidance_node` + map + robot ảo (`fake_robot_sim.py`), không cần LiDAR/CAN/IMU.

**RViz trên WSL:** cần WSLg (Windows 11) hoặc X server. Nếu không có GUI: `rviz:=false`.

## Cấu hình MQTT

Thiết lập qua biến môi trường (khuyến nghị):

```bash
export MQTT_HOST=your-broker-host
export MQTT_PORT=1883
export MQTT_USERNAME=client
export MQTT_PASSWORD=your-password
```

## Hardware

- LiDAR: RPLidar S2 (`/dev/lidar`) — dùng `sllidar_ros2`
- CAN: Waveshare USB-CAN (`/dev/usbcan`)
- IMU: BNO055 qua I2C (`/dev/i2c-1`)
- Platform: NVIDIA Jetson

## Migration notes (ROS1 → ROS2)

- Build: `catkin_make` → `colcon build`
- Launch: `roslaunch pkg file.launch` → `ros2 launch pkg file.launch.py`
- Messages: `utils.msg.CmdVel` (Python)
- **Tất cả ROS nodes custom đã chuyển sang Python (`rclpy`)** — không còn `rclcpp`
- `rplidar_ros` (ROS1) đã bị bỏ qua khi build; dùng `sllidar_ros2` thay thế
- MQTT scripts: Python 3 (`python3`)
