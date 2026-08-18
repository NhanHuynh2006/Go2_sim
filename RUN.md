# Chạy nhanh

Mở terminal mới (hoặc `source ~/.bashrc`), rồi:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

## Kiểm tra sim chạy được

```bash
ros2 launch unitree_go2_sim unitree_go2_launch.py            # có GUI
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true # kèm RVIZ
ros2 run teleop_twist_keyboard teleop_twist_keyboard         # lái thử
```

Lệnh `/cmd_vel` đi thẳng tới gait controller. Lưu ý: gait chỉ đạt **41 %** vận tốc
thẳng và **59 %** vận tốc quay so với lệnh (trần thật ~0.17 m/s và ~0.31 rad/s),
nên nếu gõ 0.5 m/s thì robot vẫn chỉ đi ~0.17 m/s.

## Định vị GPS + IMU + leg odometry

```bash
ros2 launch go2_localization go2_gps_sim.launch.py rviz:=true
```

Một run có ghi log, chạy ngầm:

```bash
ros2 launch go2_localization go2_gps_sim.launch.py \
    headless:=true drive:=true log:=true gps_sigma:=1.5 run_name:=thu_nghiem
ros2 run go2_localization analyze_traj -- ~/go2_experiments/thu_nghiem
```

## LiDAR odometry và SLAM

Cần world có cấu trúc đứng — trên mặt phẳng trống thì scan matching trượt:

```bash
WORLD=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/urban.sdf
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$WORLD

# 3D: FAST-LIO2 + KISS-ICP + logger, cùng một quỹ đạo
ros2 launch go2_localization lidar_odom.launch.py log:=true run_name:=so_sanh

# 2D: slam_toolbox
ros2 launch go2_localization slam_2d.launch.py
ros2 run go2_localization slam_eval --ros-args -p use_sim_time:=true -p duration:=140.0
```

## Nav2

```bash
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$WORLD
ros2 launch go2_navigation navigation.launch.py
# rồi gửi goal từ RVIZ, hoặc:
ros2 run go2_navigation gps_waypoint_follower -- --lat 10.85065 --lon 106.77185
```

## Nhận diện vật thể

```bash
WORLD=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/detection.sdf
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$WORLD
ros2 launch go2_perception detection_eval.launch.py
```

## Nhiều robot

```bash
ros2 launch unitree_go2_sim multi_robot_launch.py robots:=3 headless:=true
ros2 topic pub /go2_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## Toàn bộ ma trận thí nghiệm

```bash
ros2 run go2_localization run_experiments -- --configs A B C D E F G H I J --seeds 5
ros2 run go2_localization analyze_traj -- ~/go2_experiments --aggregate
```

Chi tiết từng phần: [docs/STACK.md](docs/STACK.md). Kết quả đo:
[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md). Những lỗi đã tìm ra:
[docs/FINDINGS.md](docs/FINDINGS.md).
