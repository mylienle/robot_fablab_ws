# Robot Fablab Workspace

ROS 1 (Melodic) Catkin workspace cho robot di động trong nhà tại Fab Lab.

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
| `rplidar_ros` | Driver RPLidar S2 |
| `rover_2dnav` | Nav stack tham khảo (move_base/TEB) — không dùng chính |

## Dependencies bên ngoài

```bash
# ROS Melodic packages
sudo apt install ros-melodic-robot-localization ros-melodic-amcl \
  ros-melodic-map-server ros-melodic-cartographer-ros

# IMU driver (clone vào src/, đã gitignore)
cd src && git clone https://github.com/tu-darmstadt-ros-pkg/ros-imu-bno055.git
```

## Build

```bash
cd ~/robot_fablab_ws
catkin_make
source devel/setup.bash
```

## Chạy

```bash
# Vận hành chính: localization + guidance + MQTT
roslaunch launch_manager amcl_localization.launch

# Chỉ guidance (debug)
roslaunch launch_manager navi.launch

# Mapping với Cartographer
roslaunch slam slam_mapping.launch

# Gazebo simulation
roslaunch robot_fablab gazebo.launch
```

## Chạy trên WSL (không có robot)

1. Copy workspace vào WSL, ví dụ `~/robot_fablab_ws`
2. Cài dependencies ROS (Melodic/Noetic tùy distro)
3. Build và chạy sim:

```bash
cd ~/robot_fablab_ws
catkin_make
source devel/setup.bash
roslaunch launch_manager sim_dev.launch
```

Sim này chạy `guidance_node` + map + robot ảo (`fake_robot_sim.py`), không cần LiDAR/CAN/IMU.

**RViz trên WSL:** cần WSLg (Windows 11) hoặc X server. Nếu không có GUI: `rviz:=false`, xem log bằng `rostopic echo /Cmd_vel`.

**Gazebo trên WSL:** thường nặng và khó hơn sim_dev; chỉ thử nếu đã cài Gazebo + GPU/display ổn.

## Cấu hình MQTT

Thiết lập qua biến môi trường (khuyến nghị):

```bash
export MQTT_HOST=your-broker-host
export MQTT_PORT=1883
export MQTT_USERNAME=client
export MQTT_PASSWORD=your-password
```

## Hardware

- LiDAR: RPLidar S2 (`/dev/lidar`)
- CAN: Waveshare USB-CAN (`/dev/usbcan`)
- IMU: BNO055 qua I2C (`/dev/i2c-1`)
- Platform: NVIDIA Jetson
