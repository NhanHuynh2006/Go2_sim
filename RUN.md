# Chạy cái gì, bằng lệnh nào

Mỗi khối dưới đây là **một thí nghiệm chạy được ngay**. Trừ khi ghi rõ, mọi
terminal đều cần:

```bash
source /opt/ros/lyrical/setup.bash        # Ubuntu 26.04; trên 22.04 là humble
source ~/ros2_ws/src/unitree_go2_ros2/go2_sim/bin/activate
source ~/ros2_ws/install/setup.bash
```

Cài lần đầu trên máy mới (26.04): `sudo bash tools/setup_ubuntu26.sh` cho các gói
ROS còn thiếu, `bash tools/setup_venv.sh` cho Python (venv `go2_sim/`, không đụng
Python hệ thống), rồi build bằng `python3 -m colcon build --symlink-install` khi
venv đang bật — để node Python chạy bằng python của venv.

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

### 4b. GoVoice đầy đủ (mic → STT → Reflex/Combo/LLM → robot sim), 1 hoặc 2 robot

Phần trên chỉ là bộ parser nhỏ trong repo này. Trợ lý thật (`~/Documents/Go2_assitant`,
cái chạy trên Jetson của robot) có backend ROS riêng (`robot_ros.py`) để lái Go2 trong
Gazebo; pipeline vẫn dùng chung mã với robot thật. Chi tiết: `Go2_assitant/README_SIM.md`.

```bash
# T1: nhà mô phỏng voice_house.sdf (cửa, bàn, ghế, bếp, chỗ sạc...)
ros2 launch go2_voice voice_sim.launch.py              # 1 robot
ros2 launch go2_voice voice_sim.launch.py robots:=2    # 2 robot: go2_0, go2_1
# T2
cd ~/Documents/Go2_assitant && source venv/bin/activate
python3 run_sim.py --voice      # "con một ra cửa, còn con hai vào bếp", "cả hai chào đi"
```

Robot mang RealSense **D435i** gắn trước đầu (`camera:=d435i`, mặc định của launch này;
`camera:=none` để tiết kiệm GPU). `go_to` tránh vật cản bằng bản đồ dựng từ LiDAR + D435i, A\*,
phanh phản xạ, và luật nhường đường giữa hai robot. Nhà `voice_house.sdf` có đồ đạc chắn giữa
đường và một bậc thấp 12 cm (LiDAR không thấy khi lại gần, D435i thì thấy). Tạo lại nhà bằng
`python3 tools/gen_voice_house.py unitree_go2_description/worlds/default.sdf > unitree_go2_description/worlds/voice_house.sdf`.

Đánh giá định lượng (bảng kết quả trong `Go2_assitant/RESEARCH_NOTES.md`):

```bash
ros2 launch go2_voice voice_sim.launch.py headless:=true [robots:=2]
cd ~/Documents/Go2_assitant && python3 eval_sim.py --suite single|multi --trials 2
```

`voice_sim.launch.py` chạy sim bằng **CycloneDDS** (`rmw:=`), giống Go2 thật. Với Fast DDS,
`ros_gz_bridge` thỉnh thoảng ngừng gửi LiDAR/depth cho tiến trình mới sau vài lần tiến
trình khác bị tắt ngang, và chỉ khỏi khi khởi động lại sim. `run_sim.py` tự đặt cùng RMW.
Để chạy thêm script ROS riêng song song với mô phỏng, đặt
`export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.

Người đi bộ (vật cản động): `python3 ~/Documents/Go2_assitant/movers.py --crowd 3`
(Social Force), hoặc `movers.py` (1 người đi qua lại).

Lưu ý khi đo: `gazebo/odom` là **toạ độ world**, kể cả với con spawn ở (0, 1.5). Số đo hai
con ghi ở đây trước ngày 2026-11-20 đã cộng chỗ spawn hai lần, nên con 2 lệch 1.5 m. Đừng
dùng số đó.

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

### 6.1 Digital twin — Go2 thật hiện trên map trong RViz

Robot và laptop cùng Wi-Fi. IP robot đổi theo mạng (lấy trong app hoặc router).

```bash
# T1 — đẩy bridge lên robot và chạy nền (tự khởi động lại nếu sập)
cd ~/ros2_ws/src/unitree_go2_ros2/go2_bringup
ssh -i ~/.ssh/go2_key unitree@<ip-robot> mkdir -p go2_bridge
scp -i ~/.ssh/go2_key scripts/go2_hardware_bridge.py scripts/start_hardware_bridge.sh \
    config/cyclonedds_go2.xml unitree@<ip-robot>:go2_bridge/
ssh -i ~/.ssh/go2_key unitree@<ip-robot> \
    'nohup bash ~/go2_bridge/start_hardware_bridge.sh > ~/go2_bridge/bridge.log 2>&1 < /dev/null &'

# T2 — laptop
ros2 launch go2_bringup twin.launch.py
```

Twin đi theo odometry LiDAR-IMU của robot (`rt/utlidar/robot_odom`), chân cử động
theo `rt/lf/lowstate` (20 Hz). Bridge mặc định **không** chuyển LiDAR (tốn CPU và
tranh Wi-Fi với pose); cần thì thêm `--lidar-rate 5`. Muốn thấy map/định vị của
app Unitree Go thì thêm `--slam`: chấm đỏ là scan hiện tại đặt theo định vị của
app, **chấm đỏ không đè lên tường của map = định vị (heading) đang sai.**

Giật/trễ trong RViz gần như luôn là Wi-Fi. Đo ngày 2026-09-11: tắt LiDAR và bỏ
`lowstate` 502 Hz đưa CPU bridge từ 100 % xuống 11 %; best-effort thay reliable bỏ
được các khoảng dừng 0.4–1 s; còn lại trễ ~75 ms và khoảng trống ~200 ms là do
**Wi-Fi laptop ở chế độ tiết kiệm điện**. Tắt tạm thời (mất khi khởi động lại):

```bash
iw dev wlo1 get power_save            # "on" là thủ phạm
sudo iw dev wlo1 set power_save off
```

Hotspot điện thoại cũng tự ngủ; router thật hoặc chế độ AP của robot ổn định hơn.

Không đặt bridge trong `/tmp` của robot: robot xoá `/tmp` mỗi lần khởi động, mất
file cấu hình Cyclone, bridge chết với `rmw handle is invalid` và vòng lặp cứ thế
khởi động lại mãi.

Terminal nào khác muốn đọc topic của robot phải export giống launch:

```bash
export ROS_DOMAIN_ID=1
export FASTDDS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix go2_bringup)/share/go2_bringup/config/fastdds_go2.xml
```

Thiếu dòng thứ hai, chỉ một `ros2 topic echo` cũng làm bridge trên robot sập
(CycloneDDS 0.10 không đọc được type object của Fast DDS 3) — bridge tự dậy lại
sau 2 s, nhưng mất dữ liệu. Dừng bridge: `ssh ... 'pkill -f "^bash /home/unitree/go2_bridge/start_hardware_bridge"'`
(phải có `^`: không neo thì pattern khớp luôn dòng lệnh của chính phiên ssh và giết nó).

### 6.2 Quét map bằng stack của dự án (không qua app)

Ghi thẳng trên robot (Wi-Fi chỉ ~1.5–2 MB/s, dựng map qua Wi-Fi sẽ rớt quét),
cắt gọn, chép về, rồi dựng map trên laptop. Tất cả trong một lệnh:

```bash
bash ~/ros2_ws/src/unitree_go2_ros2/tools/scan_map.sh lab     # ROBOT_IP=... nếu IP đổi
# đi bằng tay cầm, xong bấm Enter hoặc Ctrl+C -> ~/go2_maps/lab.{pcd,tum,pgm,yaml}
```

Từng bước, nếu cần làm tay:

```bash
R="ssh -i ~/.ssh/go2_key unitree@<ip-robot>"

# 1. bắt đầu ghi (~1.7 MB/s)
$R 'source /opt/ros/foxy/setup.bash; source ~/cyclonedds_ws/install/local_setup.bash;
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"eth0\"/></Interfaces></General></Domain></CycloneDDS>"
    mkdir -p ~/maps; nohup ros2 bag record -o ~/maps/lab /utlidar/cloud /utlidar/imu /utlidar/robot_odom \
      > ~/maps/record.log 2>&1 < /dev/null & echo $! > ~/maps/record.pid'

# 2. đi bằng tay cầm: đứng yên 5 s -> đi chậm -> về đúng điểm và hướng xuất phát -> đứng yên 5 s

# 3. dừng ghi, cắt phần đứng yên, chép về
$R 'kill -INT $(cat ~/maps/record.pid)'
scp -i ~/.ssh/go2_key tools/slim_bag.py unitree@<ip-robot>:~/maps/
$R 'source /opt/ros/foxy/setup.bash; cd ~/maps && python3 slim_bag.py lab lab_slim'
rsync -a -e "ssh -i ~/.ssh/go2_key" unitree@<ip-robot>:maps/lab_slim ~/go2_maps/

# 4. dựng map: ra lab.pcd (3D), lab.tum (quỹ đạo), lab.pgm/.yaml (cho Nav2)
tools/map_from_bag.sh ~/go2_maps/lab_slim ~/go2_maps/lab
```

**Map được đặt theo odometry của chính robot** (`/utlidar/robot_odom`, có trộn
động học chân), không phải FAST-LIO. Lần quét thật đầu tiên (2026-09-11, hành lang
vòng quanh khối nhà, đi 122 m): một nửa số điểm của L1 nằm trong 0.4 m — LiDAR gắn
trên đầu gần như chỉ thấy mặt đất trước mũi. FAST-LIO không có gì để bám theo
chiều đi, đo dư 27 % ở 9 m đầu rồi phân kỳ khi đang đi thẳng (map "nổ", `pcd_to_grid`
đòi 296 GB). Odometry của robot khép cùng vòng đó còn lệch 1.2 m, lớp sàn dày 5 cm.
Chi tiết trong `tools/odom_map.py`. Ở chỗ có tường gần xung quanh thì thử lại
FAST-LIO: `METHOD=fastlio tools/map_from_bag.sh ...`.

Config FAST-LIO là `go2_localization/config/fast_lio_go2_real.yaml`. Ngoại tham
LiDAR→IMU trong đó **đo trên robot**, không lấy từ URDF: L1 gắn lộn ngược, chúc
15°; để ma trận đơn vị (như config cũ trong `~/go2_mapping_dev` trên robot) là sai ~165°.

### 6.3 Điều hướng robot tới một điểm trên bản đồ đã xây dựng

Cần một map từ mục 6.2 (`~/go2_maps/lab.{pcd,yaml,pgm}`).

```bash
# robot: bridge có LiDAR và kênh lệnh (lệnh chỉ đi qua khi có --allow-motion)
ssh -i ~/.ssh/go2_key unitree@<ip-robot> \
    'pkill -f "^bash /home/unitree/go2_bridge/start_hardware_bridge"; \
     nohup bash ~/go2_bridge/start_hardware_bridge.sh --lidar-rate 5 --allow-motion \
     > ~/go2_bridge/bridge.log 2>&1 < /dev/null &'

# laptop: twin + định vị + Nav2 + RViz
ros2 launch go2_bringup go2_real.launch.py map:=$HOME/go2_maps/lab
```

Trong RViz: đợi log `localised` (bộ định vị tự thử mọi hướng quanh điểm xuất phát
lượt quét). Chấm đỏ (**Matched scan**) phải đè lên chấm xám (tường của map). Nếu
robot không ở gần điểm xuất phát, dùng **2D Pose Estimate** chỉ đại khái chỗ nó
đứng (hướng không cần đúng). Rồi **2D Goal Pose** để chọn đích.

Trước lần chạy thật đầu tiên:

1. Robot **đứng** (tay cầm: L2+A hai lần), đèn đầu xanh. Lúc nằm, dịch vụ vận
   động từ chối lệnh: đo được `StopMove` trả `-1` khi robot đang nằm.
2. Người cầm tay cầm đứng cạnh robot. **L2+B = giảm chấn khẩn cấp**, luôn dùng
   được. Đẩy cần của tay cầm cũng giành lại quyền điều khiển.
3. Đích đầu tiên cách 1–2 m, hành lang trống.
4. Bridge tự `StopMove` khi mất lệnh 0.5 s (Wi-Fi rớt, Nav2 chết, gập laptop).
   Tốc độ bị kẹp ở 0.5 / 0.3 m/s và 0.8 rad/s (`--max-vx/--max-vy/--max-wz`).

Đã kiểm chứng: định vị trên dữ liệu phát lại (khai sai 90° vẫn về đúng tới
1 cm; bám suốt 3 phút đi bộ, độ khớp 0.92–1.00) và trên robot thật (tự định vị
khi đang nằm, đứng yên thì rung ±1 cm); Nav2 lập đường và phát lệnh 20 Hz tới
`/go2/cmd_vel`; kênh lệnh chạy thử khô với vận tốc 0 (nhận lệnh → `Move` →
`StopMove` sau 0.5 s). Robot thực đi theo lệnh `Move` đã kiểm chứng ngày
2026-09-12 — nhưng **không phải qua Nav2**: costmap cục bộ của Nav2 bị các vệt
địa hình rời rạc thổi phồng thành tường, planner từ chối lập đường. Xem 6.4.

Bộ định vị (`go2_localization/map_localizer.py`) khớp 2 giây quét gần nhất với
map theo x, y, góc. Ba bài học đo được trên robot thật:
- ICP (điểm–điểm lẫn điểm–đường) kẹt ở cực tiểu cục bộ 5–10° vì vật lặt vặt quanh
  robot. Tìm tương quan vét cạn (như Cartographer) rồi mới ICP thì về đúng.
- LiDAR trên đầu nhìn thấy **chân trước của chính robot**: một phần ba số điểm
  của lượt quét. Có hộp lọc thân `scan_match.BODY_BOX` cho cả dựng map, định vị
  và Nav2.
- Đứng yên mà cứ khớp lại liên tục thì chỉ thêm nhiễu. Giờ chỉ khớp lại sau khi
  đi 10 cm hoặc xoay 3°.


### 6.4 Robot tự đi hết map (chạy trên máy tính của robot)

Nav2 không dùng được ở đây: costmap cục bộ của nó bị các vệt địa hình rời rạc
của L1 thổi phồng thành tường quanh chân, planner từ chối lập đường. Phần cục
bộ được thay bằng ba tầng, mỗi tầng có căn cứ:

| tầng | thuật toán | khi nào | căn cứ |
|---|---|---|---|
| bám tuyến | **Regulated Pure Pursuit** | mặc định | Macenski et al., *Autonomous Robots* 2023; hệ điều hướng hầm mỏ trên robot 4 chân đạt 100 % / 717 m / 0.38–0.48 m/s chỉ bằng CPU với đúng bộ này |
| tránh vật cản | **MPPI** | khi cung RPP bị chắn | Williams et al., *IEEE T-RO* 34(6) 2018; Macenski et al., *RAS* 168, 2023 xếp trên DWB |
| lập lại đường | **A\*** trên lưới map | khi MPPI cũng bí | Nav2 SmacPlanner2D; A\* cho một đích, Dijkstra cho tour |

Tuyến phủ toàn map vẫn lập bằng **Dijkstra** (`tools/plan_route.py`) — đó là truy
vấn nhiều đích: phải biết khoảng cách tới *tất cả* điểm chưa thăm mới chọn được
điểm gần nhất, việc A\* không làm được. Cách này trùng với bài Frontiers 2025
làm trên chính Go2 EDU (bộ xương hình thái + Dijkstra láng giềng gần nhất).

```bash
# 1. laptop: lập tuyến phủ hết map
python3 tools/plan_route.py --map ~/go2_maps/lab --start <x> <y>

# 2. chép sang robot (một lần) và build bằng colcon ngay trên robot
ssh unitree@<ip> 'mkdir -p ~/go2_ws/src'
rsync -a --exclude __pycache__ go2_localization go2_navigation unitree@<ip>:go2_ws/src/
scp ~/go2_maps/lab.{pcd,pgm,yaml} ~/go2_maps/lab_route.txt unitree@<ip>:go2_maps/
ssh unitree@<ip> 'source /opt/ros/foxy/setup.bash && cd ~/go2_ws && \
    colcon build --packages-select go2_localization go2_navigation --symlink-install'

# 3. robot: bridge, rồi ros2 launch
ssh unitree@<ip> 'nohup bash ~/go2_bridge/start_hardware_bridge.sh \
    --lidar-rate 10 --terrain-rate 5 --allow-motion > ~/go2_bridge/bridge.log 2>&1 &'
ssh unitree@<ip> 'source /opt/ros/foxy/setup.bash && \
    source ~/cyclonedds_ws/install/local_setup.bash && \
    source ~/go2_ws/install/setup.bash && \
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=1 \
      CYCLONEDDS_URI=file://$HOME/go2_bridge/cyclonedds_go2.xml && \
    ros2 launch go2_navigation go2_auto.launch.py map:=$HOME/go2_maps/lab \
      init_x:=<x> init_y:=<y>'

# 4. laptop: chỉ còn là màn hình
ros2 launch go2_bringup go2_real.launch.py map:=$HOME/go2_maps/lab \
    nav:=false localize:=false laser_scan:=false
```

Chạy khô, không đụng tới robot: thêm `cmd_topic:=/go2/cmd_vel_dryrun`.

**Vì sao phải chạy trên robot.** Một lượt quét L1 là 128 kB. Đẩy sang laptop ở
10 Hz là 1,9 MB/s — nghẽn liên kết, và liên kết nghẽn thì `/go2/odom` tụt từ
151 Hz xuống 4 Hz. Bridge dừng robot sau 0,5 s không có lệnh, nên người nhìn thấy
robot **đi–dừng–đi**. Đo trước và sau khi dời lên robot:

| | trước (trên laptop) | sau (trên robot) |
|---|---|---|
| `/go2/odom` laptop nhận | 4 Hz | 44 Hz |
| `/go2/lidar/points` laptop nhận | 0,32 Hz (bridge phát 15 Hz) | không cần gửi |
| RTT Wi-Fi | 500–900 ms | 9–70 ms |
| số tick phải phanh | 99 % | 0 % |
| lệch tuyến | 12 m (mất bám) | 0,08–0,18 m |

Hai thứ khác cũng phải sửa mới hết giật:

- **Power save Wi-Fi trên laptop** là nguồn latency lớn nhất: tắt nó kéo RTT từ
  ~500 ms xuống ~37 ms và odom từ 4 Hz lên 44 Hz, *trước cả* khi dời code. Đã
  tắt vĩnh viễn ở `/etc/NetworkManager/conf.d/wifi-powersave-off.conf`.
- **Hai bridge cùng chạy.** Script khởi động tự hồi sinh tiến trình con, nên
  `pkill` hụt để lại bản cũ phát song song. Kiểm bằng
  `ps -o pid,args -C python3 | grep bridge` — phải chỉ có **một** dòng.

**CPU hay GPU, Python hay C++.** Đo trên Orin Nano của robot (ngân sách một chu
kỳ 10 Hz là 100 ms):

| việc | thời gian |
|---|---|
| dựng cửa sổ cục bộ (hai trường khoảng cách 80×80) | 1,3 ms CPU |
| regulated pure pursuit | 0,19 ms CPU |
| MPPI 800 quỹ đạo | 13 ms CPU |
| **MPPI 8192 quỹ đạo** | **14,6 ms GPU** |
| A\* một đường vòng 6 m | 2,3 ms CPU |
| bridge / định vị, đo bằng `top` | 34 % / 21 % của **một** lõi trong sáu |

GPU chỉ thắng sau khi **bỏ hết vòng lặp Python theo thời gian** trong MPPI:
bản đầu lặp 20 bước, mỗi bước phóng vài kernel CUDA tí hon, và tốn 53 ms cho
8192 quỹ đạo — *chậm hơn CPU*. Viết lại bằng tổng tích luỹ (`cumsum`) cho cả
quỹ đạo lẫn ràng buộc gia tốc thì còn 14,6 ms. Chia việc: **GPU lo MPPI**
(song song thuần tuý), **CPU lo phần rẽ nhánh** — A\*, Dijkstra, khớp bản đồ.

Chưa cần C++: phần nặng đã là CUDA/numpy (mã C bên dưới, và numpy/torch **nhả
GIL** khi tính), phần Python thuần chỉ còn khâu nối. Về "chia luồng bằng ROS":
`python3 -m go2_navigation.tour_driver` **chính là** node ROS 2 đó — `ros2 run`
chỉ tìm entry point rồi exec cùng file ấy. Song song thật có được nhờ **nhiều
tiến trình** (bridge, `map_localizer`, `tour_driver` là ba node riêng, ba lõi
riêng); `MultiThreadedExecutor` của rclpy vẫn kẹt GIL nên không giúp cho việc
nặng CPU.

**Những luật đến từ các lần chạy hỏng.**

1. *Tiến độ là hình chiếu lên tuyến, chỉ tìm về phía trước.* Bản đầu chỉ tăng
   chỉ số khi robot vào trong 0,35 m của điểm kế tiếp; lệch một chút là chỉ số
   đứng im vĩnh viễn và robot đi lang thang theo con mồi đóng băng.
2. *Chấm điểm hướng theo độ bám tuyến, tuyệt đối không theo độ thoáng.* Bản đầu
   thưởng cho hướng thoáng hơn; hành lang này hở một bên ra ngoài trời nên nó
   bị hút sang phải và suýt đi ra khỏi nhà.
3. *Mọi hướng còn phải được bản đồ cho phép.* Ô mà bản đồ chưa từng thấy bị coi
   là vật cản, nên robot không rời được sàn đã khảo sát.
4. *Xoay tại chỗ khi đích lệch quá 50°.* Không có nó, đích nằm sau lưng là
   không thể với tới trong giới hạn lái, và robot chạy **thành vòng tròn**.
5. *RPP phải tự giới hạn gia tốc.* Nav2 giao việc này cho node
   `velocity_smoother` riêng; ở đây không có, và thiếu nó vận tốc nhảy
   0,25 m/s trong một chu kỳ — robot đặt chân theo cú nhảy đó.
6. *Chi phí MPPI phải lấy trung bình theo bước, không phải tổng.* Cộng dồn thì
   lệch tuyến 20 bước đắt gấp 20 lần lệch 1 bước, nên **đứng im (≈11) rẻ hơn
   lách (≈48)** và bộ điều khiển rung tại chỗ trước vật cản thay vì đi vòng.
7. *Đường vòng phải có trần độ dài.* A\* đáp lại một chỗ tắc 6 m bằng một vòng
   116 m quanh toà nhà — đó là chuyến đi khác, không phải đường né.
8. *Không lái khi định vị kém.* `map_localizer` phát chất lượng khớp qua
   `pose.covariance`; điểm dưới 0,6 kéo dài 3 s thì bộ điều khiển đứng yên.
   Robot **nằm** thì 86 % số điểm quét là thân nó, chỉ còn ~400 điểm để khớp:
   fitness rớt còn 0,38 và vị trí nhảy 10 m.

Nguồn vật cản chính là `/go2/terrain/obstacles` — bản đồ độ cao do chính robot
tính, đã ở hệ `base_link`, đã cắt bỏ thân robot, chỉ giữ ô cao hơn nền 12 cm;
7 kB một bản, nhỏ hơn lượt quét thô 18 lần. Đám mây L1 là nguồn phụ và được
**cân bằng theo IMU** trước khi lọc chiều cao: thân robot chúi vài độ mỗi sải
chân, ở 1,5 m phía trước sàn nâng 0,16 m trong hệ `base_link` và bị tính thành
vật cản — robot phanh vì chính mặt đất nó đang đứng.

Kiểm chứng: `go2_navigation/test/test_tour_planners.py` mô phỏng trên chính map
thật (bám tuyến mượt, MPPI đi vòng qua vật cản rồi trả lại cho RPP, A\* từ chối
xuyên tường, A\* mở ít nút hơn Dijkstra). Trên robot thật 2026-09-12: bám tuyến
lệch 0,08–0,18 m ở 0,45 m/s, 0 % tick phanh, định vị fitness 0,87–0,96 /
rmse ~2 cm; chạy khô toàn bộ đường ống bằng `ros2 launch` trên robot.

**Còn nợ:** chạy trọn 250 m tour bằng kiến trúc ba tầng — dừng ở pin 22 %.

---

### 6.5 Hợp nhất mọi cảm biến + AI + digital twin đầy đủ

Mọi thứ dưới đây chạy **trên Orin của robot**; laptop chỉ hiển thị.

```
RealSense D435i ─ màu ─▶ YOLO11n (TensorRT FP16, GPU) ─▶ detection_range ─▶ người/vật 3D
                 ├ depth ─▶ dải vật cản trong base_link (san bằng theo IMU Go2) ─▶ /go2/camera/obstacles
                 └ IMU ──┐
Go2 IMU ─────────────────┼─▶ EKF robot_localization ─▶ /go2/odom/fused
Odom LiDAR-inertial Go2 ─┘
L1 LiDAR ─▶ map_localizer (khớp map) ─▶ map→odom
tour_driver hợp nhất vật cản: LiDAR + height map Unitree + depth camera + vòng né quanh người
```

**Chạy khi test** (robot đứng, người cầm tay cầm bên cạnh, `L2+B` = giảm chấn khẩn):

```bash
# robot — bridge, CHỈ MỘT bản (kiểm: ps -o args -C python3 | grep -c bridge  → 1)
ssh unitree@<ip> 'cd ~/go2_bridge && nohup bash ./start_hardware_bridge.sh \
    --lidar-rate 10 --terrain-rate 5 --allow-motion --max-vx 0.6 > bridge.log 2>&1 &'

# robot — cảm nhận + EKF + định vị + điều khiển, một lệnh
ssh unitree@<ip>
source /opt/ros/foxy/setup.bash && source ~/cyclonedds_ws/install/local_setup.bash \
  && source ~/go2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=1 YOLO_AUTOINSTALL=False \
       CYCLONEDDS_URI=file://$HOME/go2_bridge/cyclonedds_go2.xml
ros2 launch go2_navigation go2_auto.launch.py map:=$HOME/go2_maps/lab init_x:=<x> init_y:=<y>
#   chạy khô trước: thêm cmd_topic:=/go2/cmd_vel_dryrun
#   tắt EKF nếu nó làm hỏng: fused_odom:=false (laptop cũng phải fused_odom:=false)

# laptop — RViz twin + bảng thông số + scene graph
ros2 launch go2_bringup go2_real.launch.py map:=$HOME/go2_maps/lab onboard:=true fused_odom:=true
```

**Hiệu chuẩn vị trí lắp camera (một lần, sau khi camera nhận):** robot đứng yên,
nhìn thẳng vào tường/đồ vật trong 3 m, rồi `ros2 run go2_perception camera_calibrate`.
Chiều cao, roll, pitch đo từ mặt sàn; x, y, yaw khớp tường với LiDAR. Ghi
`~/go2_maps/camera_extrinsic.txt`, rồi khởi động lại launch. Chưa hiệu chuẩn thì
bảng thông số báo vàng "NOT calibrated" và node dùng giá trị đoán.

**Danh sách kiểm tra khi test** — nhìn bảng thông số, theo thứ tự:

1. Dải trên cùng xanh "OK". Đỏ thì nó ghi rõ lý do (topic nào im, cổng lái bị chặn vì sao).
2. CAMERA: `connected`, màu/depth ~15 Hz, gyro ~200 Hz. Nếu `NOT connected: no RealSense on USB`
   xem mục camera không nhận bên dưới.
3. TOPIC RATES: `odom/fused` ~40 Hz, `lidar/points` ~8–10 Hz, `terrain/obstacles` **>0 khi robot đứng**
   (khi nằm Unitree không gửi height map — đo được, không phải lỗi).
4. Đi chậm qua một cái thùng: RViz hiện ô xanh lam (depth) trên thùng; robot lách bằng MPPI
   (NAVIGATION mode = `avoiding`), rồi về `tracking`.
5. Người đứng trước robot: hộp đỏ có nhãn "person 90% 2.1 m" trên RViz, dòng "People in view",
   và robot giữ khoảng cách rộng hơn.
6. **San bằng khi đi:** nếu `Nearest: camera` hoặc `lidar` nhảy về < 1 m theo nhịp bước
   trên sàn trống, dấu san bằng sai — báo lại (xem ghi chú bên dưới).
7. So `odom/fused` với `odom` thô: đi một vòng, dừng; nếu twin lệch khỏi map rõ rệt khi dùng
   fused mà không lệch với `fused_odom:=false`, giữ bản thô.

**Camera không nhận.** Ngày 2026-09-13, sau khi gắn theo hướng dẫn Unitree, Orin
(192.168.123.18) **không ghi nhận một sự kiện USB nào** trong 56 phút: bus USB3 10 Gbps
trống, không có cả lỗi `device descriptor` (lỗi đó mới là thiếu nguồn/cáp kém). Im
lặng hoàn toàn nghĩa là đầu cáp chưa nối dữ liệu tới Orin này. Cách phân xử:
cắm **cùng camera + cùng cáp vào laptop** — laptop thấy `8086:0b3a` thì camera và cáp
tốt, lỗi ở cổng dock (đảo đầu Type-C, thử cổng khác, hoặc cổng đó nối vào mainboard
.161 chứ không phải Orin); laptop cũng không thấy thì do cáp (nhiều cáp C–C chỉ sạc,
không có đường USB 3). Trên robot có bộ ghi sự kiện USB chạy nền: `tail ~/usb_watch.log`
ngay sau khi cắm lại. Không cần khởi động lại gì: `realsense_node` tự dò lại mỗi 3 s.

**Số đo trên Orin Nano của robot:**

| | |
|---|---|
| YOLO11n TensorRT FP16 / PyTorch (ảnh 640) | 15,9 ms (63 FPS) / 29,7 ms — cả hai ra đúng bus + 4 người |
| YOLO trong node ROS, chuỗi đầy đủ với ảnh giả | 21 ms/khung; nhấc 3D đúng (2,5 m + camera 0,30 m = 2,8 m) |
| EKF `/go2/odom/fused` | 40 Hz |
| LiDAR cho twin (viz_relay) / đám mây thô | 6,2 kB/s / 1,9 MB/s |
| RTT Wi-Fi khi chạy đủ hệ | 36 ms |

**Lỗi thật đã bắt được trước khi test** (chạy khô trên robot và bài test trên laptop):

- `level()` **quay ngược chiều** — thay vì triệt 0,16 m sàn nổi lên khi thân chúi, nó nhân đôi
  lên 0,32 m. Có cả trong `tour_driver` đang chạy. Sửa sang `Ry(pitch)Rx(roll)`. Dấu IMU kiểm
  bằng gia tốc kế (cùng dấu với pitch từ quaternion); phép thử sàn L1 ở góc 1–2° không phân
  xử được vì sàn ngoài trời có dốc — **cần xác nhận khi robot bước** (mục 6 danh sách trên).
- rclpy Foxy: `Node.__init__` dùng `with self.handle` — method tên `handle` trong node camera
  che mất nó, node chết lúc khởi tạo. Đã quét mọi node, không còn trùng tên.
- Parser YAML của Foxy từ chối mảng trộn `0` với `0.05` → `ekf_node` chết; viết toàn số thực.
- TensorRT 8.5 gọi `np.bool` (numpy 1.24 đã xoá) → khôi phục alias trong detector.
- `pip install ultralytics` kéo PyTorch CPU đè bản CUDA của NVIDIA → cài `--no-deps`, tắt
  `YOLO_AUTOINSTALL`.
- Bridge phát odom/IMU với **hiệp phương sai toàn 0** — với EKF đó là "tin tuyệt đối", cổng loại
  bỏ nhảy vọt vô dụng. Đã đặt giá trị thật.
- **`Marker` và `vision_msgs` từ Foxy không giải mã được trên laptop** (RViz: "Fast CDR exception
  deserializing Marker"; đo được 0 bản tin). Qua Wi-Fi chỉ gửi kiểu không đổi giữa các bản ROS
  (JSON, Path, PointStamped, PointCloud2, Odometry); `twin_relay` trên laptop dựng lại Marker và
  Detection3DArray bằng kiểu của chính nó.
- EKF lọc odom **vi phân** (không lấy vị trí), để cú nhảy 10 m từng thấy biến thành vận tốc vô
  lý và bị cổng Mahalanobis loại.

---

### 6.6 LiDAR Ouster OS1-32 SR và vụ robot treo

**Cảm biến:** `OS-1-32-U2-SR`, sn 122544004472, firmware v3.1.0. Đã cấu hình qua HTTP API
(lưu vĩnh viễn trong cảm biến): IP tĩnh **192.168.123.40/24**, `udp_dest` **192.168.123.18**
(Orin), lidar 7502, IMU 7503, `1024x10`, profile `RNG19_RFL8_SIG16_NIR16`. Đo trên Orin:
10,0 khung/s, 640 gói/s, 32,8 Mbit/s, ~13 000 điểm/khung, IMU 100 Hz.

```bash
# đọc / đổi cấu hình (từ Orin hoặc máy cùng mạng 192.168.123.x)
curl http://192.168.123.40/api/v1/sensor/config
curl -X POST http://192.168.123.40/api/v1/sensor/config --data-raw '{"udp_dest":"192.168.123.18"}'
curl -X DELETE http://192.168.123.40/api/v1/system/network/ipv4/override   # bỏ IP tĩnh
# driver ROS trên robot (không cần ouster-sdk — pip trên Ubuntu 20.04 cài không được)
ros2 run go2_perception ouster_node          # hoặc go2_onboard.launch.py ouster:=true
# xem riêng LiDAR trên laptop
rviz2 -d $(ros2 pkg prefix go2_bringup)/share/go2_bringup/rviz/ouster.rviz
```

Cổng LAN của robot **không dành riêng được** cho LiDAR: Orin chỉ có một card mạng dây
(`eth0`) và đó là đường duy nhất tới mainboard 192.168.123.161. LiDAR dùng chung mạng với IP
riêng. Vị trí lắp (`~/go2_maps/ouster_extrinsic.txt`) **chưa hiệu chuẩn**.

**Vì sao robot treo (2026-09-13).** Ping vẫn trả lời nhưng SSH, `ps` và mọi dịch vụ đều đứng.
Nhật ký kernel:

```
nvme nvme0: frozen state error detected, reset controller
pcieport 0004:00:00.0: AER: Uncorrected (Non-Fatal) ... Surprise Down Error
INFO: task jbd2/nvme0n1p1-:207 blocked for more than 241 seconds   (blk_queue_enter)
```

Đường PCIe tới **ổ SSD hệ điều hành** rớt, hàng đợi đĩa đóng băng, mọi tiến trình cần đĩa
treo theo. Treo khi và chỉ khi **OS1 lấy nguồn từ robot** — kể cả khi dây LAN của nó cắm vào
laptop. Khi chạy đơn lẻ, camera đạt đủ 15 Hz. Chuyển OS1 sang adapter ngoài: ổn, 0 lỗi
NVMe. Kết luận: **sụt áp trên đường nguồn dùng chung với SSD**. Để tự hành, cấp nguồn OS1 từ
pin qua **bộ DC-DC riêng** (chịu dư công suất lúc khởi động, thêm tụ lọc), không chung đường
với Orin. Cùng triệu chứng trên diễn đàn NVIDIA (Orin NX, "frozen state error detected").

Đã cài thêm `go2-nvme-stable.service` (tắt ASPM, NVMe APST = 0) để giảm rủi ro; riêng biện pháp này
**không đủ** chống sụt áp. Gỡ: `sudo systemctl disable go2-nvme-stable`. Nhật ký hệ thống đã
chuyển sang lưu vĩnh viễn để lần treo sau còn bằng chứng.

**Camera:** gán `bytes` vào trường dữ liệu message trên Foxy tốn 182 ms/ảnh 640×480 (kiểm
từng phần tử); `array.array('B', …)` 0,2 ms. Sửa trong camera, bridge, map_localizer,
viz_relay, YOLO → camera từ 3 Hz lên **15 Hz**, IMU gyro 200 / accel 100 Hz. RealSense chạy
**USB 2.1** ở cổng hiện tại (đủ 640×480@15 + IMU cùng lúc).

---

### 6.7 Hợp nhất 2 LiDAR + 3 IMU, hiệu chuẩn, quét map lại

**Đã chạy trên robot (2026-09-15):**

- **EKF** `robot_localization`: odometry của Go2 (vi phân) + tốc độ quay yaw từ **IMU Go2 + IMU
  D435i + IMU OS1** → `/go2/odom/fused`, **50 Hz**. Trên robot đi trên sàn (2D) các IMU góp
  tốc độ quay; gia tốc kế không dùng vì chân dậm gây rung.
- **`lidar_merge`**: L1 + OS1 vào `base_link`, bỏ thân robot → `/go2/lidar/merged`. OS1 thấy
  tường 360° xa 10 m (cho định vị/map), L1 thấy mặt đất sát chân (cho vật cản thấp).
  `map_localizer` và `camera_calibrate` tự dùng đám mây hợp nhất khi OS1 đã hiệu chuẩn.
- Thử tải 3 phút đủ mọi cảm biến (nguồn OS1 mới): **0 lỗi NVMe**, CPU ~34%/lõi, 61 °C.

**Thứ tự bắt buộc — mọi hợp nhất đều sai nếu vị trí lắp sai:**

1. **Robot đứng yên trong hành lang có tường** (không nằm: L1 khi nằm thấy 86 % là thân robot).
   ```bash
   ros2 run go2_perception lidar_calibrate --ros-args -p seconds:=30.0   # OS1 so với L1
   ros2 run go2_perception camera_calibrate                               # camera
   ```
   `lidar_calibrate`: khớp sàn (roll/pitch/cao), dò mọi hướng trên tường (chịu được OS1 lắp
   ngược) — mỗi hướng ICP riêng, chấm bằng độ trùng trong vùng cả 2 cùng thấy — rồi ICP 6 bậc tự
   do. **Từ chối lưu** nếu rmse > 5 cm, trùng < 50 % (trong 10 cm), hoặc một vị trí lắp khác
   khớp gần bằng (chênh < 0,08). Kết quả 2026-09-15 (robot đứng): x 0,245 y −0,039 z 0,104 m,
   rpy −0,7/1,5/2,2°, rmse 1,2 cm, trùng 0,63. Bản cũ chỉ ICP ra sai (x 0,64 m, yaw 76°).
   `camera_calibrate` cần **sàn trống ~2 m trước camera**: vật sát ống kính bị tưởng là sàn
   (ra roll 92°) — nay bị chặn nếu roll > 20° hoặc pitch > 45°.
2. Khởi động lại `ouster_node` và `lidar_merge` để nạp vị trí lắp.
3. **Quét map lại** bằng cả 2 LiDAR — map cũ chỉ từ L1 (thưa, nhiều đoạn mỏng, định vị chỉ đạt
   fitness 0,7–0,9):
   ```bash
   bash tools/scan_map_fused.sh lab2        # trên laptop; dắt robot đi hết khu, về điểm đầu
   # map dựng thẳng từ odom bị lệch hướng (tường đôi) -> dựng lại có scan matching + loop closure:
   python3 tools/slam_map.py ~/go2_maps/lab2_<stamp> -o ~/go2_maps/lab2 \
       --cloud-topic /go2/lidar/merged --odom-topic /go2/odom --cloud-in-base --blind 0
   python3 tools/plan_route.py --map ~/go2_maps/lab2 --start <x> <y>
   ```
   **Odom của Go2 đo thiếu ~19 %.** Trên đường 150 m, ICP giữa các khung OS1 cách nhau 2 s đi
   xa hơn odom 1,19–1,21 lần ở mọi tốc độ; map sửa bằng LiDAR dài 60 m, map odom 50 m. Vòng
   kín không lộ ra lỗi này (sai tỉ lệ vẫn khép vòng). Bridge nay nhân x/y odom với
   `--odom-scale 1.19` (mặc định); `1.0` = odom gốc. Map `lab` cũ dựng với odom gốc.
   Map gửi lên robot: cắt z trong [−0,7; 2,2] m (3,5 triệu điểm) — định vị fitness 0,94–0,96, rmse 2,4 cm.
   `map_localizer` giờ subscribe best-effort (trước đó không nhận được `/go2/lidar/merged`).
4. **Hiệu chuẩn lệch (bias) con quay hồi chuyển:** `go2_perception/imu_bias` lấy trung bình
   mỗi gyro lúc robot đứng yên (odom báo không chạy, không xoay), trừ đi, rồi xoay về base_link
   qua vị trí lắp đã đo; ghi ra `~/go2_maps/imu_bias.txt` và nạp lại khi khởi động.
   Lệch đo được: OS1 −0,23 °/s, IMU thân −0,32/−0,34/+0,17 °/s. Fuse gyro thô làm hướng trôi
   5°/phút; sau khi trừ lệch, đứng yên 60 s odom fuse chỉ lệch +0,05° (odom gốc +0,04°).
   **IMU của D435i không dùng được khi camera chạy USB 2.1** — đo 2026-09-16: mở được module,
   khai báo đủ tần số, nhưng không ra khung nào kể cả khi đã tắt luồng ảnh. Cần cáp/cổng USB 3.
5. Chạy tự hành trên map mới: `go2_auto.launch.py map:=$HOME/go2_maps/lab2` (mặc định
   `merged_lidar:=true`, `fused_odom:=true`).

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

Bốn lỗi đã sửa ngày 2026-11-20 trên Lyrical, trước đó không con nào đi được: namespace bị
lặp (`/go2_0/go2_0/cmd_vel`), robot ngã ngửa vì được thả từ 0.6 m, hai controller dùng chung
một lệnh spawner nên controller effort không có gain, và CHAMP chạy 200 Hz làm controller
effort xuất lực 0 (robot nằm bẹp). Chi tiết ghi trong comment của `multi_robot_launch.py`.

Lỗi CHAMP 200 Hz cũng có ở **một con** (`unitree_go2_launch.py`), giờ đặt `loop_rate: 60`.
Nó chỉ lộ ra khi CPU rảnh, tức là khi CHAMP chạy được đúng 200 Hz, nên trước đây lúc có lúc
không. Gặp chắc chắn sau khi teleport bằng `gz service .../set_pose`. Các run cũ không bị
ảnh hưởng nếu lúc đó robot vẫn đứng được. `camera:=` (mặc định `none` cho nhiều con) bỏ chiếc
D455 trước đây được render mà không ai bridge.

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

## 10. Sơ đồ kiến trúc

Không cần sim, không cần ROS. Sơ đồ đã dựng sẵn, mở thẳng bằng trình duyệt:

```bash
xdg-open docs/architecture/go2-architecture.html
```

Một file HTML độc lập, không gọi mạng. Trong đó có dark/light, tìm kiếm node,
bấm vào một node để soi đúng các quan hệ của nó, ba guided view
(*Ước lượng vị trí*, *Vòng điều khiển*, *Tri giác*), và Export ra PNG/SVG/WebM.

**Sửa sơ đồ.** Nguồn là [docs/architecture/go2-arch.json](docs/architecture/go2-arch.json)
— 12 node, 16 quan hệ, mỗi cạnh là một topic có thật. Sửa JSON rồi dựng lại bằng
skill `archify`:

```bash
ARCHIFY=~/.claude/skills/archify

# kiểm tra trước khi dựng: bố cục, nhãn đè tuyến, đường cắt nhau, độ đọc được
node $ARCHIFY/bin/archify.mjs validate architecture docs/architecture/go2-arch.json \
    --quality showcase --repo-root .

# dựng lại file HTML
node $ARCHIFY/bin/archify.mjs deliver architecture docs/architecture/go2-arch.json \
    docs/architecture/go2-architecture.html --quality showcase --repo-root .
```

Vừa sửa vừa xem, tự dựng lại mỗi lần ghi file JSON:

```bash
node $ARCHIFY/bin/archify.mjs preview architecture docs/architecture/go2-arch.json \
    docs/architecture/go2-architecture.html --quality showcase --repo-root .
# -> preview http://127.0.0.1:<port>/
```

`--repo-root .` là bắt buộc: mỗi node khai báo `sources` trỏ vào file thật trong
repo, và archify từ chối dựng nếu không xác minh được 13 tham chiếu đó. Badge
`SRC` trên mỗi node là kết quả xác minh này, nên sơ đồ không thể trôi khỏi code
mà vẫn build được.

Kiểm tra hiển thị thật trên Chrome (tràn khung, cỡ chữ, hai theme):

```bash
node $ARCHIFY/bin/archify.mjs visual-check docs/architecture/go2-architecture.html
```

> Một quan hệ có thật **không** được vẽ: `safety_layer` subscribe thẳng
> `/velodyne_points/points` để veto vật cản. `go2_bringup` đã dùng hết các cạnh
> hình còn trống nên cạnh thứ tư không định tuyến sạch được — sự thật này nằm ở
> sublabel của node và thẻ *An toàn*, không phải ở một mũi tên.
>
> Phần khung viewer (Light/Dark, Present, Export, Legend) là tiếng Anh: archify
> chỉ hỗ trợ `meta.locale` là `en` và `zh-CN`. Toàn bộ nội dung sơ đồ là tiếng Việt.

---

Chi tiết từng phần: [docs/STACK.md](docs/STACK.md) · Kết quả đo:
[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) · Lỗi đã tìm ra và cách sửa:
[docs/FINDINGS.md](docs/FINDINGS.md)


---

## 8. Điều hướng theo chuẩn: LiDAR odometry + định vị 3D + địa hình + smoother (2026-09-17)

Làm lại phần lõi sau lần chạy ngoài sân 16/9 (mất dấu sau góc rẽ, nhấp nhấp, chúi đầu), theo cách
các hệ robot 4 chân ngoài thực địa làm (FAST-LIO2 T-RO 2022, KISS-ICP RA-L 2023, elevation mapping
Miki et al. IROS 2022, Nav2 velocity smoother). Mọi con số dưới đây đo **offline trên chính lần quét
sân 154 m** (`tools/eval/`), không phải ước lượng.

```
/go2/lidar/merged ─┬─▶ lidar_odometry (KISS-ICP) ─▶ /go2/odom/lidar_scan ─▶ odom_carrier (+ odom chân) ─▶ /go2/odom/lio
                   ├─▶ map_localizer3d (ICP 3D lên map, có cổng kiểm tra) ─▶ /go2/localization/map_odom
                   └─▶ terrain_map (bậc, lề, hố, dốc) ─▶ /go2/terrain/untraversable
tour_driver ─▶ /go2/cmd_vel_raw ─▶ cmd_smoother (50 Hz, giới hạn gia tốc) ─▶ /go2/cmd_vel ─▶ bridge
```

| Thành phần | Trước | Sau (đo trên đường đi thật) |
|---|---|---|
| Odometry | chân Unitree: trôi hướng 1,9°/phút | KISS-ICP: 0,2°/phút |
| Định vị | 2D, mất dấu ở góc rẽ | 3D: sai số trung vị 8 cm, p95 25 cm, không lúc nào mất dấu; vẫn vậy khi che 150° quanh robot 1 phút và khi khởi đầu lệch 1,5 m / 25° |
| Map sai | — | từ chối (fitness 0,41) |
| Vật cản mặt đất | không thấy | bậc lên/xuống ≥12 cm, hố ≥10 cm, dốc >30°; 0 "hố" giả trên sân |
| Người đứng giữa đường | kẹt 60 s | vượt qua trong 20,7 s (mô phỏng có độ trễ dáng đi) |
| Lệnh xuống robot | nhảy 0↔0,3 m/s mỗi 0,1 s, có lúc đứt | 50 Hz đều, gia tốc ≤0,6 m/s², phanh ≤1,0 m/s² |

**Khởi động:** robot phải bắt đầu gần điểm bắt đầu quét map (mặc định `init_x/y/yaw = 0`), hoặc đưa
2D Pose Estimate trong RViz — tìm trong ±2 m, ±30°. Tìm mù toàn map *không* được dùng: thử trên
dữ liệu thật chỉ đúng 1/4 lần và nhận nhầm map của toà nhà khác 1/4 lần.

```bash
bash tools/deploy_robot.sh                                   # từ laptop: copy + build trên robot
# trên robot (bridge đã chạy với --allow-motion --max-vx 1.0):
ros2 launch go2_navigation go2_auto.launch.py map:=$HOME/go2_maps/yard cmd_topic:=/go2/cmd_vel_dryrun
# twin trên laptop (mặc định odom_topic /go2/odom/lio):
ros2 launch go2_bringup twin.launch.py
```
Mỗi lần chạy ghi bag nhẹ vào `~/runs/` (lệnh thô + lệnh đã làm mượt, các odometry, định vị, địa hình).

**Đo trên Orin (2026-09-17, cả stack chạy thử):** KISS-ICP 11,5 ms/khung, 10,5 Hz; `/go2/odom/lio`
48 Hz (bằng odom chân). Hai điều quyết định con số này:
- KISS-ICP giữ khoá GIL của Python suốt lúc đăng ký khung → tách thành 2 tiến trình
  (`lidar_odometry` + `odom_carrier`); gộp chung thì odom chỉ ra 26 Hz.
- OpenBLAS để nhiều luồng thì luồng chờ quay tròn: `odom_carrier` ăn 177% CPU, load 13/6 lõi, KISS-ICP
  chậm lên 62 ms. `go2_auto.launch.py` đặt `OPENBLAS_NUM_THREADS=1` cho mọi tiến trình.
- **Hiệu năng tối đa, cố định mỗi lần bật (2026-09-17):** chip là **Orin Nano 8GB** (p3767-0003,
  JetPack 5.1.1) — chỉ có 2 chế độ nguồn, **15W là cao nhất** (không có MAXN/25W; bản "Super" 25W cần
  JetPack 6.2). Service `go2-max-performance` (script `go2_bringup/scripts/go2_max_performance.sh`)
  mỗi lần khởi động: đặt chế độ 15W rồi chạy `jetson_clocks` → 6 lõi CPU ghim 1,51 GHz, GPU ghim 625 MHz,
  quạt tối đa (không tụt xung khi rảnh). Đo sau 2 phút chạy cả stack: 66 °C, 0 lỗi NVMe,
  KISS-ICP 12,4 ms, YOLO 18,8 ms.
  ```bash
  scp go2_bringup/scripts/go2_max_performance.sh go2_bringup/scripts/go2-max-performance.service unitree@<robot>:/tmp/
  sudo install -m 755 /tmp/go2_max_performance.sh /usr/local/sbin/ && \
  sudo install -m 644 /tmp/go2-max-performance.service /etc/systemd/system/ && \
  sudo systemctl daemon-reload && sudo systemctl enable --now go2-max-performance
  ```

Ảnh camera trên twin: 640 px, JPEG 80, 5 Hz (~150 kB/s) — trước là 424 px, JPEG 60 nên mờ.
