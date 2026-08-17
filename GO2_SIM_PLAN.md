# KẾ HOẠCH KHAI THÁC Go2_sim (Humble + Harmonic)

> Workspace: `~/ros2_ws/src/unitree_go2_ros2` → remote `origin` = `NhanHuynh2006/Go2_sim`
> Mốc chặn: **SoICT 2026 — 16/09** (còn ~4 tuần từ 17/08)

---

## 0. HIỆN TRẠNG REPO (đã kiểm chứng bằng đọc source, không phải đoán)

| Thành phần | Trạng thái thật | Ghi chú |
|---|---|---|
| Dual EKF | ✅ CÓ, nhưng **chỉ trong `odom` frame** | `base_to_footprint_ekf` + `footprint_to_odom_ekf`, fuse leg-odom + IMU. **Không đụng GPS.** |
| GPS `/gps/fix` | ✅ CÓ (NavSat plugin) | ⚠️ `position_covariance` = **toàn 0** (bridge không mang covariance) |
| `navsat_transform_node` | ❌ CHƯA CÓ | Phải tự thêm |
| Global EKF (`map` frame) | ❌ CHƯA CÓ | Phải tự thêm |
| `map`→`odom` TF | ⚠️ Đang là **static TF giả** (`map_to_odom_tf_node`) | **Phải tắt** khi bật global EKF |
| Depth camera D455 | ✅ **ĐÃ CÓ SẴN** (README ghi sai) | `realsense_d455.xacro`, đã include dòng 17 của robot xacro |
| Velodyne 3D + LiDAR L1 | ✅ CÓ | `/velodyne_points/points`, `/unitree_lidar/points` |
| Nav2 | ❌ CHƯA CÓ | Phải cài + cấu hình |
| `cmd_vel` | ✅ | Controller sub `cmd_vel/smooth`, đã remap → `/cmd_vel` |

**Topic map đầy đủ (từ `gazebo_bridge` trong launch):**
```
/clock                    rosgraph_msgs/Clock
/imu/data                 sensor_msgs/Imu
/joint_states             sensor_msgs/JointState
/odom                     nav_msgs/Odometry
/gps/fix                  sensor_msgs/NavSatFix       <- covariance = 0 !
/velodyne_points/points   sensor_msgs/PointCloud2
/unitree_lidar/points     sensor_msgs/PointCloud2
/rgb_image                sensor_msgs/Image
/d455/image               sensor_msgs/Image
/d455/depth_image         sensor_msgs/Image
/d455/points              sensor_msgs/PointCloud2
/d455/camera_info         sensor_msgs/CameraInfo
/cmd_vel                  geometry_msgs/Twist         <- điều khiển robot
```

---

## PHASE 0 — SANITY CHECK (nửa ngày, làm NGAY)

Mục tiêu: xác nhận mọi sensor thực sự publish trước khi xây gì lên trên.

```bash
# T1
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true

# T2 — kiểm tra tần số thực tế của TỪNG topic
ros2 topic hz /imu/data                 # kỳ vọng ~100-250 Hz
ros2 topic hz /gps/fix                  # kỳ vọng ~10 Hz
ros2 topic hz /velodyne_points/points
ros2 topic hz /unitree_lidar/points
ros2 topic hz /d455/depth_image         # kỳ vọng ~15 Hz
ros2 topic hz /d455/points
ros2 topic hz /odom

# Xác nhận covariance GPS có phải toàn 0 không
ros2 topic echo /gps/fix --once

# Xem TF tree đã đủ chưa
ros2 run tf2_tools view_frames
evince frames.pdf
```

**Checklist PASS:**
- [ ] Tất cả topic trên đều có tần số > 0
- [ ] `/gps/fix` có `latitude`/`longitude` hợp lệ (không NaN)
- [ ] TF tree liên thông: `map → odom → base_footprint → base_link → {các sensor}`
- [ ] `/d455/depth_image` hiện được trong RViz (encoding `32FC1`)

**Nếu FAIL:** ghi lại topic nào chết → sửa trước, đừng đi tiếp.

**Commit:** `chore: baseline sanity check on humble+harmonic`

---

## PHASE 1 — GPS/IMU FUSION CHO BÀI SoICT (tuần 1-2) ★ ƯU TIÊN CAO NHẤT

Đây là phần phục vụ trực tiếp bài báo. Kiến trúc theo đúng chuẩn Nav2 GPS tutorial.

### 1.1. Sửa lỗi covariance = 0 (BẮT BUỘC, làm đầu tiên)

`navsat_transform` và global EKF đọc `position_covariance` để cân trọng số. Covariance = 0 → hành vi không xác định. Repo README tự thừa nhận lỗi này và gợi ý viết relay node.

Tạo package mới (tách riêng, đừng sửa vào code upstream):

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python go2_localization \
  --dependencies rclpy sensor_msgs nav_msgs geometry_msgs tf2_ros
```

**File: `go2_localization/go2_localization/gps_covariance_relay.py`**

Node đọc `/gps/fix`, stamp diagonal covariance khớp đúng noise model đã khai trong SDF, publish ra `/gps/fix_cov`:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

class GpsCovarianceRelay(Node):
    def __init__(self):
        super().__init__('gps_covariance_relay')
        # Khớp <noise> trong unitree_go2_description SDF:
        #   horizontal std = 0.5 m -> var = 0.25
        #   vertical   std = 0.8 m -> var = 0.64
        self.declare_parameter('horizontal_stddev', 0.5)
        self.declare_parameter('vertical_stddev', 0.8)
        h = self.get_parameter('horizontal_stddev').value
        v = self.get_parameter('vertical_stddev').value
        self.cov = [h*h, 0.0, 0.0,
                    0.0, h*h, 0.0,
                    0.0, 0.0, v*v]
        self.pub = self.create_publisher(NavSatFix, '/gps/fix_cov', 10)
        self.sub = self.create_subscription(NavSatFix, '/gps/fix', self.cb, 10)
        self.get_logger().info(f'GPS covariance relay: h={h}m v={v}m')

    def cb(self, msg):
        msg.position_covariance = self.cov
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub.publish(msg)

def main():
    rclpy.init()
    rclpy.spin(GpsCovarianceRelay())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

> **Điểm ăn tiền cho bài báo:** node này cho phép anh **quét sweep noise level** (0.5m / 1.5m / 3m / 5m) để vẽ đường degradation curve của EKF. Đây chính là loại ablation mà reviewer SoICT muốn thấy. Tham số hoá sẵn từ đầu.

### 1.2. Thêm navsat_transform + global EKF

**File: `go2_localization/config/global_ekf.yaml`**

Điểm cần chú ý khi cấu hình `navsat_transform_node`:

| Param | Giá trị cho sim này | Lý do |
|---|---|---|
| `frequency` | `30.0` | |
| `magnetic_declination_radians` | `0.0` | Sim không mô phỏng từ trường. **Robot thật ở HCMC: tra tại NOAA calculator** |
| `yaw_offset` | `0.0` | IMU Gazebo theo chuẩn **ENU** (yaw=0 hướng Đông). IMU thật thường 0 = Bắc → khi đó đặt `1.5707963` |
| `zero_altitude` | `true` | Robot đi mặt đất, khoá Z giảm nhiễu |
| `broadcast_utm_transform` | `false` | Tránh đụng TF của global EKF |
| `publish_filtered_gps` | `true` | Để xuất `/gps/filtered` cho việc đánh giá |
| `use_odometry_yaw` | `false` | Dùng yaw từ IMU |
| `wait_for_datum` | `false` | Auto lấy fix đầu tiên làm gốc `map` |

Global EKF (`ekf_filter_node_map`): `world_frame: map`, `odom_frame: odom`, `base_link_frame: base_footprint`, `two_d_mode: true`, fuse:
- `odom0: /odom` (leg odometry — chỉ lấy vx, vy, vyaw, **không lấy x/y** vì bị drift)
- `imu0: /imu/data` (chỉ lấy yaw + vyaw)
- `odom1: /odometry/gps` (output của navsat_transform — lấy x, y)

### 1.3. Tắt static map→odom TF (nếu quên bước này sẽ vỡ TF tree)

Trong `unitree_go2_sim/launch/unitree_go2_launch.py`, thêm launch arg `use_gps:=true` để **loại `map_to_odom_tf_node`** khỏi `LaunchDescription` khi bật GPS. Hai nguồn cùng publish `map→odom` sẽ làm TF nhảy loạn.

### 1.4. Thiết lập gốc toạ độ địa lý

Sửa `unitree_go2_description/worlds/default.sdf`, khối `<spherical_coordinates>` → đặt lat/lon khu vực test thật của anh (sân HCMUTE) để số liệu sim khớp với thực nghiệm ngoài trời sau này.

### 1.5. Bộ đánh giá định lượng (phần này mới là thứ đi vào bài báo)

**File: `go2_localization/go2_localization/traj_eval.py`**

Sim có **ground truth tuyệt đối** — đây là lợi thế lớn nhất so với robot thật. Lấy GT từ plugin `gz-sim-pose-publisher-system` (đã có sẵn trong repo, xem `unitree_go2_gazebo.xacro`).

Node cần log ra CSV: `t, gt_x, gt_y, gt_yaw, ekf_x, ekf_y, ekf_yaw, gps_x, gps_y, legodom_x, legodom_y`

Metric xuất ra:
- **ATE** (Absolute Trajectory Error) — RMSE/mean/median/max
- **RPE** (Relative Pose Error) trên cửa sổ 1m / 5m / 10m
- **Lateral error trong Frenet frame** ← đúng contribution của bài anh
- **Drift rate** (% quãng đường)

Dùng `evo` để cross-check kết quả (chuẩn cộng đồng, reviewer tin):
```bash
pip install evo --upgrade
evo_ape tum gt.tum ekf.tum -va --plot --save_results ekf.zip
evo_traj tum gt.tum ekf.tum legodom.tum --ref=gt.tum -p --plot_mode=xy
```

### 1.6. Ma trận thí nghiệm (chạy batch, xuất bảng cho paper)

| Config | Leg odom | IMU | GPS | Mục đích |
|---|---|---|---|---|
| A (baseline) | ✅ | ✅ | ❌ | Cho thấy drift thuần tuý |
| B | ✅ | ✅ | ✅ σ=0.5m | Full pipeline, GPS tốt |
| C | ✅ | ✅ | ✅ σ=1.5m | GPS trung bình |
| D | ✅ | ✅ | ✅ σ=3.0m | GPS kém (đô thị) |
| E | ✅ | ✅ | ✅ σ=5.0m | GPS rất kém |
| F | ✅ | ✅ | ✅ có dropout 10s | Mô phỏng mất tín hiệu (canyon/tán cây) |
| G | ❌ | ✅ | ✅ | Ablation: bỏ leg odometry |

Mỗi config chạy **≥ 5 lần** với seed khác nhau → báo cáo mean ± std. Reviewer sẽ hỏi variance nếu anh chỉ chạy 1 lần.

**Deliverable Phase 1:** 1 bảng ATE/RPE + 2 hình (quỹ đạo XY overlay, error-vs-time) + 1 hình degradation curve (ATE theo GPS noise). Đủ cho một section Experiments.

**Commit:** `feat: add navsat_transform + global EKF with GPS covariance relay`

---

## PHASE 2 — LIDAR SLAM / POINT CLOUD (tuần 2, chạy song song Phase 1)

### 2.1. Lựa chọn — khuyến nghị theo thứ tự

| Option | Ưu | Nhược | Khi nào chọn |
|---|---|---|---|
| **KISS-ICP** | Cài dễ nhất, không cần IMU, ít param | Không dùng IMU → kém khi xoay nhanh | **Bắt đầu ở đây** để có baseline nhanh |
| **FAST-LIO2** | LiDAR-inertial tightly-coupled iterated EKF + ikd-tree; đã chứng minh trên quadruped | Cần config extrinsic LiDAR↔IMU chuẩn; nhiều fork ROS2 chất lượng khác nhau | Nếu cần odometry chất lượng cao |
| **slam_toolbox** | Có sẵn apt, ổn định | Chỉ 2D → phải hạ point cloud xuống laserscan | Nếu chỉ cần map 2D cho Nav2 |

> Lưu ý về FAST-LIO2: bản gốc là ROS1. Có nhiều fork ROS2 (`Ericsii/FAST_LIO`, `Caltech-AMBER/FAST_LIO_ROS2`, `MIT-SPARK/spark-fast-lio`). Bản MIT-SPARK có sẵn config Velodyne (`config/velodyne_mit.yaml`) — dễ adapt nhất cho sim này. Đa số fork **bắt buộc cài `livox_ros_driver2` trước khi build** dù anh không dùng Livox.

> Lưu ý kỹ thuật: FAST-LIO cần mỗi point có field `time` (per-point timestamp) để khử méo do chuyển động. Point cloud từ Gazebo Harmonic **có thể không có field này** → sẽ thấy warning `Failed to find match for field 'time'`. Kiểm tra bằng `ros2 topic echo /velodyne_points/points --field fields --once` **trước khi** mất thời gian build.

### 2.2. Đường nhanh nhất — slam_toolbox (2 giờ, làm trước để có kết quả)

```bash
sudo apt install -y ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan

ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args -r cloud_in:=/velodyne_points/points -r scan:=/scan \
  -p target_frame:=base_footprint -p min_height:=-0.2 -p max_height:=0.5 \
  -p angle_min:=-3.14 -p angle_max:=3.14 -p range_max:=30.0 \
  -p use_sim_time:=true

ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

### 2.3. KISS-ICP (baseline 3D)

```bash
cd ~/ros2_ws/src
git clone https://github.com/PRBonn/kiss-icp
cd ~/ros2_ws && colcon build --packages-select kiss_icp && source install/setup.bash

ros2 launch kiss_icp odometry.launch.py topic:=/velodyne_points/points use_sim_time:=true
```

**Deliverable:** so sánh 3 nguồn odometry (leg-odom / EKF-GPS / LiDAR-odom) trên cùng ground truth → thêm 1 bảng nữa cho paper.

---

## PHASE 3 — VERIFY DEPTH CAMERA (nửa ngày — HẠ ƯU TIÊN vì đã có sẵn)

README ghi ❌ nhưng thực tế đã có. Chỉ cần kiểm tra:

```bash
ros2 topic hz /d455/depth_image
ros2 topic echo /d455/camera_info --once     # fx, fy, cx, cy có hợp lệ không
ros2 run rqt_image_view rqt_image_view /d455/depth_image
```

**Ba lỗi thường gặp cần kiểm tra:**
1. **`clip.far` = 10.0m** trong xacro — có thể quá ngắn cho navigation ngoài trời. Cân nhắc nâng lên 20m.
2. **`camera_info` frame_id** có khớp `gz_frame_id` (`d455_camera_link`) không — sai là point cloud lệch.
3. **Optical frame convention** — REP-103 yêu cầu `*_optical_frame` (Z forward, X right). Nếu `use_nominal_extrinsics="true"` của `realsense2_description` đã tạo đủ thì OK, nếu không phải thêm static TF.

Nếu cần depth cho pipeline nhận diện: bật thêm bridge cho aligned depth, và nâng resolution từ 640×480 nếu cần.

---

## PHASE 4 — GoVoice BRIDGE (tuần 3 — sau khi bài báo đã có số liệu)

### 4.1. Kiến trúc

```
Voice (Vietnamese) → STT → Intent Parser → Safety Layer → /cmd_vel → CHAMP → Gazebo
                                                ↑
                                    /d455/points, /velodyne_points/points
                                    (obstacle veto)
```

Điểm nối duy nhất cần biết: **publish `geometry_msgs/Twist` lên `/cmd_vel`**. `quadruped_controller_node` subscribe `cmd_vel/smooth`, đã remap sang `/cmd_vel` trong launch. Không cần đụng gì thêm.

### 4.2. Tại sao test trong sim có giá trị thật

Sim không thay thế được test trên robot thật, nhưng nó cho phép làm 3 việc **không thể làm an toàn trên Go2 thật**:

1. **Fuzz test intent parser** — bắn 200 câu lệnh tiếng Việt (kể cả câu sai, câu mơ hồ, câu nguy hiểm) qua pipeline, xem có lệnh nào lọt xuống thành Twist bất thường không. Trên robot thật một lệnh sai = robot đâm tường.
2. **Test safety layer** — cố tình ra lệnh "đi thẳng" khi có tường trước mặt, verify obstacle veto chặn được. Lặp 100 lần không tốn gì.
3. **Đo latency end-to-end** — audio in → Twist out. Sim cho `/clock` chính xác nên đo được deterministic.

### 4.3. Giới hạn phải biết trước

- CHAMP là gait controller **generic**, không phải firmware Unitree. Dáng đi, giới hạn vận tốc, phản ứng động lực học **khác** Go2 thật.
- Các lệnh cấp cao của Unitree SDK (`StandUp`, `Damp`, `BalanceStand`, `Hello`...) **không tồn tại** trong sim này. Chỉ map được các lệnh vận tốc (tiến/lùi/trái/phải/xoay).
- ⇒ Sim dùng để test **logic phần mềm**, không dùng để tune tham số điều khiển cho robot thật.

### 4.4. Tham số gait cần biết

`unitree_go2_sim/config/gait/gait.yaml` — `max_linear_velocity_x/y`, `max_angular_velocity_z`. Đặt trần vận tốc trong safety layer **thấp hơn** các giá trị này, để khi port sang robot thật đã có sẵn margin.

---

## TIMELINE (dồn về deadline 16/09)

| Tuần | Ngày | Việc | Output |
|---|---|---|---|
| **W1** | 17–23/08 | Phase 0 + Phase 1.1–1.4 | GPS relay chạy, global EKF publish `map→odom` ổn định |
| **W2** | 24–30/08 | Phase 1.5–1.6 + Phase 2.2 | **Toàn bộ số liệu thí nghiệm xong** (bảng + hình) |
| **W3** | 31/08–06/09 | Viết Experiments + Results vào LaTeX; Phase 2.3 nếu còn giờ | Draft section hoàn chỉnh |
| **W4** | 07–13/09 | Nhờ thầy/bạn đọc phản biện, sửa; Phase 3 | Draft final |
| **Buffer** | 14–16/09 | Format Springer CCIS, check reference, nộp | **Nộp sớm 15/09** |

> Phase 4 (GoVoice) **để sau 16/09**. Đừng để nó ăn thời gian của bài báo.

**Nguyên tắc chốt:** nếu đến **hết 30/08** mà Phase 1.6 chưa ra số liệu → cắt Phase 2 và Phase 3, dồn toàn lực vào Phase 1. Một contribution có số liệu chắc chắn ăn đứt ba contribution dở dang.

---

## RỦI RO & PHƯƠNG ÁN DỰ PHÒNG

| Rủi ro | Dấu hiệu | Xử lý |
|---|---|---|
| GPS noise Gazebo không thực sự Gaussian | Residual histogram bị lệch | Kiểm tra bằng KS-test trước khi dùng làm evidence trong paper |
| TF `map→odom` nhảy loạn | RViz robot giật | Kiểm tra đã tắt `map_to_odom_tf_node` chưa; `ros2 run tf2_ros tf2_monitor` |
| `navsat_transform` không ra `/odometry/gps` | Topic im lặng | Thường do IMU thiếu `orientation` hoặc datum chưa set. Check `ros2 topic echo /imu/data --once` |
| Point cloud thiếu field `time` | FAST-LIO warning | Chuyển sang KISS-ICP, hoặc viết node stamp per-point time |
| ros-gzharmonic binary bị hỏng sau `apt upgrade` | Sim không mở | Đây là binary **non-official**. **Pin version**: `sudo apt-mark hold ros-humble-ros-gzharmonic*` |

---

## GIT WORKFLOW ĐỀ NGHỊ

Giữ code của anh **tách khỏi** code upstream để sau này còn merge được update:

```
ros2_ws/src/
├── unitree_go2_ros2/      <- upstream, sửa TỐI THIỂU (chỉ launch file)
└── go2_localization/      <- package RIÊNG của anh, toàn bộ đóng góp ở đây
```

```bash
git checkout -b feat/gps-fusion
# ... code ...
git commit -m "feat: navsat_transform + global EKF"
git push origin feat/gps-fusion
```

Kéo update từ upstream sau này:
```bash
git fetch upstream && git merge upstream/main
```

---

# TRẠNG THÁI THỰC HIỆN (cập nhật 17/08/2026)

> Chi tiết kỹ thuật: [`docs/STACK.md`](docs/STACK.md) · lỗi đã phát hiện & sửa:
> [`docs/FINDINGS.md`](docs/FINDINGS.md) · thí nghiệm: [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md)

| Mục | Trạng thái | Ghi chú |
|---|---|---|
| **Phase 0** — sanity check | ✅ XONG | `tools/phase0_sanity_check.sh`, chạy thật: tất cả topic PASS, đã ghi CPU/RAM/GPU |
| **1.1** GPS covariance relay | ✅ XONG | `go2_localization/gps_covariance_relay.py`, có sweep σ + dropout, tham số hoá sẵn |
| **1.2** navsat_transform + global EKF | ✅ XONG | `config/global_ekf.yaml`, `launch/gps_localization.launch.py`, đã chạy được `/odometry/global` + TF `map→odom` |
| **1.3** Tắt static `map→odom` | ✅ XONG | `unitree_go2_launch.py` có arg `use_gps:=true` |
| **1.4** Gốc toạ độ địa lý | ✅ XONG | `default.sdf` → HCMUTE (10.8506, 106.7718) |
| **1.5** Bộ đánh giá định lượng | ✅ XONG | `traj_logger` (CSV + TUM cho `evo`), `traj_metrics` (ATE / RPE 1-5-10 m / lateral Frenet / drift), `analyze_traj` (bảng + hình) |
| **1.6** Ma trận thí nghiệm A–G | ✅ CÓ CÔNG CỤ, đang chạy | `run_experiments` + `config/experiments.yaml`; batch 7 config × 3 seed đang chạy, kết quả ghi vào `docs/EXPERIMENTS.md`. Tăng lên 5 seed: `--seeds 5 --skip-existing` |
| **Phase 2.2** slam_toolbox (2D) | ⚠️ SẴN SÀNG, thiếu apt | `slam_2d.launch.py` + node `pointcloud_to_scan` tự viết (chạy được, 9.9 Hz). `slam_toolbox` cần `sudo apt install` — máy này không có quyền sudo không mật khẩu |
| **Phase 2.3** KISS-ICP | ⚠️ CHƯA BUILD | Lệnh + cách so sánh có trong `docs/STACK.md`; đã kiểm tra trước: point cloud **không có field `time`** → FAST-LIO2 sẽ cảnh báo, KISS-ICP thì không cần |
| **Phase 3** Depth camera | ✅ XONG | `depth_verify` chạy PASS toàn bộ; đã nâng `clip.far` 10 → 20 m; đã sửa frame quy ước quang học; thêm `depth_noise` (σ = k·z²) |
| **Phase 4** GoVoice bridge | ✅ XONG (phần sim) | Parser tiếng Việt + safety layer + fuzz 5000 câu (PASS) + đo latency (median 30 ms). STT để ngoài, chỉ cần bơm `/voice/text` |
| **Rủi ro: noise GPS có Gaussian không** | ✅ ĐÃ KIỂM TRA | Xem F1 trong FINDINGS: noise **không phải 0.5 m** mà là 0.5 **độ** (~55 km). Đã sửa mô hình sensor. Số liệu GPS chạy trước ngày 17/08 đều vô hiệu |

**Ba lỗi nghiêm trọng đã sửa** (đều ảnh hưởng trực tiếp tới số liệu bài báo):

1. Noise GPS sai đơn vị (độ ↔ mét) — sai số ~111 000 lần.
2. `/odom` có **2 publisher** (ground truth của Gazebo + EKF của CHAMP) trộn lẫn.
3. Launch argument bị rò giữa các `IncludeLaunchDescription` → config A ("không GPS")
   thực tế **vẫn có GPS**. Nếu không phát hiện, bảng baseline trong bài báo sẽ sai.

**Việc còn lại cần quyền sudo của anh** (một lệnh):

```bash
sudo apt install -y ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
                    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-smac-planner
sudo apt-mark hold ros-humble-ros-gzharmonic*
```
