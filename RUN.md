# Chạy cái gì, bằng lệnh nào

Mỗi khối dưới đây là **một thí nghiệm chạy được ngay**. Trừ khi ghi rõ, mọi
terminal đều cần:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

Quy ước: **T1**, **T2**, **T3** là các terminal khác nhau, mở song song. Sim luôn
nằm ở T1 và phải khởi động xong (~40 s) trước khi chạy T2.

Trước khi đo bất cứ thứ gì, đảm bảo không còn tiến trình cũ — một
`robot_state_publisher` sống sót từ lần chạy trước đủ để làm hỏng cả một batch
(FINDINGS F4):

```bash
pgrep -fa "gz sim|robot_state_publisher|parameter_bridge|ekf_node"
```

---

## 0. Build và kiểm tra sức khoẻ

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

# unit test (56 test, không cần sim)
python3 -m pytest src/unitree_go2_ros2/go2_voice/test \
                  src/unitree_go2_ros2/go2_localization/test \
                  src/unitree_go2_ros2/go2_perception/test \
                  src/unitree_go2_ros2/go2_navigation/test -q
```

Sanity check toàn hệ thống (11 topic + TF + tài nguyên máy):

```bash
# T1
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true
# T2
./src/unitree_go2_ros2/tools/phase0_sanity_check.sh     # -> /tmp/go2_phase0_report.txt
```

Lái thử bằng bàn phím:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

> Gait chỉ đạt **41 %** vận tốc thẳng và **59 %** vận tốc quay so với lệnh — trần
> thật là ~0.17 m/s và ~0.31 rad/s. Gõ 0.5 m/s thì robot vẫn đi 0.17 m/s.

---

## 1. Định vị GPS + IMU + leg odometry

Xem trực quan:

```bash
ros2 launch go2_localization go2_gps_sim.launch.py rviz:=true
```

Một run có ghi log rồi chấm điểm:

```bash
ros2 launch go2_localization go2_gps_sim.launch.py \
    headless:=true drive:=true log:=true gps_sigma:=1.5 run_name:=thu_nghiem \
    log_duration:=150 start_on_motion:=true
ros2 run go2_localization analyze_traj -- ~/go2_experiments/thu_nghiem
```

`start_on_motion:=true` cho logger đợi robot bắt đầu đi rồi mới tính giờ. Không
có nó thì cửa sổ đo dính đoạn robot đứng yên lúc khởi động, và cột drift % thành
vô nghĩa (ma trận 50 run để mặc định `false` để tái lập được đúng như đã chạy).

Một run với leg odometry "giống phần cứng thật" (thêm sai số tỉ lệ + trôi hướng):

```bash
ros2 launch go2_localization go2_gps_sim.launch.py \
    headless:=true drive:=true log:=true degrade_odom:=true run_name:=odom_that
```

**Toàn bộ ma trận** (10 config × 5 seed = 50 run, ~3 giờ, tự dọn tiến trình giữa
các run):

```bash
ros2 run go2_localization run_experiments -- --seeds 5
ros2 run go2_localization analyze_traj -- ~/go2_experiments --aggregate
```

Chạy một phần, bỏ qua run đã có:

```bash
ros2 run go2_localization run_experiments -- --configs H I J --seeds 5 --skip-existing
```

Đối chứng số liệu với `evo` (công cụ chuẩn của cộng đồng SLAM):

```bash
python3 src/unitree_go2_ros2/tools/evo_crosscheck.py ~/go2_experiments/B_seed0
```

---

## 2. LiDAR odometry và SLAM

Cần world **có cấu trúc đứng** — trên mặt phẳng trống scan matching trượt và
KISS-ICP nhảy tới 1.9 m mỗi scan (FINDINGS F14).

Chọn cảm biến bằng `sensor:=`. Đo được (FINDINGS F20): **L1 có sẵn trên Go2 cho
0.027 m với FAST-LIO — bằng đúng Velodyne gắn thêm**; camera depth cho 3.257 m và
chỉ phủ 24% quanh robot.

```bash
export WORLD=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/urban.sdf
```

**3D — FAST-LIO2 + KISS-ICP + leg odometry, cùng một quỹ đạo:**

```bash
# T1
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$WORLD
# T2 — chọn cảm biến: velodyne (VLP-16 gắn thêm) | l1 (LiDAR sẵn có của Go2) | camera
ros2 launch go2_localization lidar_odom.launch.py sensor:=l1 \
    log:=true run_name:=so_sanh log_duration:=140
# T3 — cho robot đi
ros2 run go2_localization waypoint_driver --ros-args -p use_sim_time:=true \
    -p pattern:=rectangle -p side_length:=6.0 -p short_side:=4.0
# xong thì chấm điểm (kiss_icp/fast_lio có gốc riêng nên phải căn)
ros2 run go2_localization analyze_traj -- ~/go2_experiments/so_sanh \
    --align kiss_icp fast_lio
```

**2D — slam_toolbox:**

```bash
# T1  (không bật GPS EKF: cả hai đều publish map->odom)
ros2 launch unitree_go2_sim unitree_go2_launch.py headless:=true use_gps:=true world:=$WORLD
# T2
ros2 launch go2_localization slam_2d.launch.py
# T3
ros2 run go2_localization slam_eval --ros-args -p use_sim_time:=true \
    -p duration:=140.0 -p save_path:=/tmp/slam_eval.csv
# T4
ros2 run go2_localization waypoint_driver --ros-args -p use_sim_time:=true -p side_length:=6.0
```

---

## 3. Nhận diện vật thể và ước lượng khoảng cách

```bash
export DET=$(ros2 pkg prefix unitree_go2_description)/share/unitree_go2_description/worlds/detection.sdf
# T1
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$DET
# T2 — YOLO + lift 3D + chấm điểm theo toạ độ thật + scene graph
ros2 launch go2_perception detection_eval.launch.py
# T3 — cho robot đi vòng để nhìn được nhiều vật thể
ros2 run go2_localization waypoint_driver --ros-args -p use_sim_time:=true \
    -p pattern:=square_loop -p side_length:=4.0
```

Kết quả: `/tmp/go2_detection_eval.json`, `/tmp/go2_scene_graph.json`.

Kiểm tra riêng camera depth:

```bash
ros2 run go2_perception depth_verify        # in PASS/FAIL từng mục
```

---

## 4. Điều khiển bằng giọng nói (GoVoice)

```bash
# T1
ros2 launch unitree_go2_sim unitree_go2_launch.py headless:=true
# T2
ros2 launch go2_voice govoice.launch.py
# T3
ros2 topic pub --once /voice/text std_msgs/msg/String "{data: 'đi thẳng 2 mét'}"
ros2 topic pub --once /voice/text std_msgs/msg/String "{data: 'quay trái 90 độ'}"
ros2 topic pub --once /voice/text std_msgs/msg/String "{data: 'dừng lại'}"
```

Fuzz 5000 câu (offline, không cần sim):

```bash
ros2 run go2_voice fuzz_test
```

---

## 5. Nav2 — tự hành

```bash
# T1
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$WORLD
# T2
ros2 launch go2_navigation navigation.launch.py
```

Gửi goal: kéo **2D Goal Pose** trong RVIZ, hoặc theo toạ độ GPS:

```bash
ros2 run go2_navigation gps_waypoint_follower -- --lat 10.85065 --lon 106.77185
ros2 run go2_navigation gps_waypoint_follower -- --waypoints duong_di.yaml
ros2 run go2_navigation gps_waypoint_follower -- --lat 10.8506 --lon 106.7718 --dry-run
# --dry-run vẫn cần sim chạy: nó gọi service /fromLL để đổi lat/lon sang khung map
```

Đo lại hệ số trượt của gait (nếu đổi tham số gait):

```bash
ros2 run go2_navigation cmd_vel_calibrator --calibrate
```

---

## 6. Sim ↔ robot thật

```bash
ros2 launch go2_bringup bringup.launch.py sim:=true          # Gazebo
ros2 launch go2_bringup bringup.launch.py sim:=false backend:=go2_ros2_sdk   # Go2 thật

ros2 run go2_bringup interface_check                          # 10 topic + 6 frame
```

Chạy `interface_check` trên robot thật rồi so hai báo cáo = đo reality gap ở mức
interface.

---

## 7. Dữ liệu cho 3D Gaussian Splatting

```bash
# T1
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=$WORLD
# T2
ros2 run go2_perception gsplat_recorder --ros-args -p use_sim_time:=true \
    -p output_dir:=~/go2_gsplat/run1
# T3
ros2 run go2_localization waypoint_driver --ros-args -p use_sim_time:=true -p side_length:=6.0
```

Ra `~/go2_gsplat/run1/{images/, transforms.json}` — đưa thẳng vào nerfstudio:

```bash
ns-train splatfacto --data ~/go2_gsplat/run1
```

---

## 8. Nhiều robot

```bash
ros2 launch unitree_go2_sim multi_robot_launch.py robots:=3 headless:=true
ros2 topic pub /go2_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
ros2 run tf2_tools view_frames                    # một cây, ba nhánh có prefix
```

---

## 9. Sinh world mới

```bash
cd ~/ros2_ws
python3 src/unitree_go2_ros2/tools/make_worlds.py terrain -o /tmp/worlds/terrain.sdf
python3 src/unitree_go2_ros2/tools/make_worlds.py random  -o /tmp/worlds/random7.sdf --seed 7
ros2 launch go2_localization go2_gps_sim.launch.py headless:=true world:=/tmp/worlds/random7.sdf
```

`random` sinh ánh sáng, ma sát (µ ∈ [0.35, 1.2]) và bố trí vật cản theo seed —
cùng seed cho ra cùng world, khác seed cho ra world khác.

---

Chi tiết từng phần: [docs/STACK.md](docs/STACK.md) · Kết quả đo:
[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) · Lỗi đã tìm ra và cách sửa:
[docs/FINDINGS.md](docs/FINDINGS.md)
