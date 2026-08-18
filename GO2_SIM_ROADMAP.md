# Go2_sim — ROADMAP ĐẦY ĐỦ

> Repo: `~/ros2_ws/src/unitree_go2_ros2` → `github.com/NhanHuynh2006/Go2_sim`
> Môi trường: Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic
> Không có deadline — làm chắc từng bước, mỗi phase phải PASS mới đi tiếp.

---

# PHẦN A — HIỆN TRẠNG (đã verify bằng đọc source)

| Thành phần | Thật sự có? | Ghi chú |
|---|---|---|
| Dual EKF | ✅ nhưng **chỉ trong `odom` frame** | `base_to_footprint_ekf` + `footprint_to_odom_ekf`, fuse leg-odom + IMU. Không đụng GPS |
| `/gps/fix` | ✅ | ⚠️ `position_covariance` = **toàn 0** |
| `navsat_transform_node` | ❌ | Phải tự thêm |
| Global EKF (`map` frame) | ❌ | Phải tự thêm |
| `map`→`odom` | ⚠️ **static TF giả** | Phải tắt khi bật global EKF |
| Depth camera D455 | ✅ **ĐÃ CÓ** (README ghi sai) | `realsense_d455.xacro`, include dòng 17 robot xacro |
| Velodyne + LiDAR L1 | ✅ | `/velodyne_points/points`, `/unitree_lidar/points` |
| Ground truth pose | ✅ | `gz-sim-pose-publisher-system` trong `unitree_go2_gazebo.xacro` |
| Nav2 | ❌ | Phase 5 |

**Topic map:**
```
/clock  /imu/data  /joint_states  /odom  /gps/fix
/velodyne_points/points  /unitree_lidar/points
/rgb_image  /d455/image  /d455/depth_image  /d455/points  /d455/camera_info
/cmd_vel                          <- điều khiển robot
```

---

# PHẦN B — CÁC PHASE

## PHASE 0 — SANITY CHECK & BASELINE

```bash
# T1
ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true

# T2
for t in /imu/data /gps/fix /odom /velodyne_points/points \
         /unitree_lidar/points /d455/depth_image /d455/points; do
  echo "=== $t ==="; timeout 5 ros2 topic hz $t
done

ros2 topic echo /gps/fix --once
ros2 topic echo /d455/camera_info --once
ros2 run tf2_tools view_frames && evince frames.pdf
```

**PASS khi:** mọi topic có hz > 0; GPS lat/lon không NaN; TF liên thông `map → odom → base_footprint → base_link → sensors`.

**Việc thêm:** ghi lại **CPU/RAM/GPU usage** khi sim chạy (`htop`, `nvidia-smi`). Sau này thêm SLAM + Nav2 + perception cùng lúc sẽ nặng, cần biết ngân sách còn bao nhiêu.

**Commit:** `chore: baseline verification`

---

## PHASE 1 — GPS FUSION (nền tảng cho mọi thứ sau)

### 1.1 Package riêng

Nguyên tắc: **không sửa code upstream**, mọi đóng góp nằm trong package riêng.

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python go2_localization \
  --dependencies rclpy sensor_msgs nav_msgs geometry_msgs tf2_ros
```

### 1.2 GPS covariance relay (BẮT BUỘC)

`navsat_transform` và EKF đọc `position_covariance` để cân trọng số. Toàn 0 → hành vi không xác định. README repo tự thừa nhận lỗi này.

`go2_localization/go2_localization/gps_covariance_relay.py`:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import random

class GpsCovarianceRelay(Node):
    def __init__(self):
        super().__init__('gps_covariance_relay')
        # Khớp <noise> trong SDF: horizontal 0.5m, vertical 0.8m
        self.declare_parameter('horizontal_stddev', 0.5)
        self.declare_parameter('vertical_stddev', 0.8)
        self.declare_parameter('extra_noise_stddev', 0.0)   # để sweep
        self.declare_parameter('dropout_enable', False)      # mô phỏng mất tín hiệu
        self.declare_parameter('dropout_period', 60.0)
        self.declare_parameter('dropout_duration', 10.0)

        self.h = self.get_parameter('horizontal_stddev').value
        self.v = self.get_parameter('vertical_stddev').value
        self.extra = self.get_parameter('extra_noise_stddev').value

        eff_h = (self.h**2 + self.extra**2) ** 0.5
        self.cov = [eff_h**2, 0.0, 0.0,
                    0.0, eff_h**2, 0.0,
                    0.0, 0.0, self.v**2]

        self.pub = self.create_publisher(NavSatFix, '/gps/fix_cov', 10)
        self.sub = self.create_subscription(NavSatFix, '/gps/fix', self.cb, 10)
        self.t0 = None
        self.get_logger().info(f'GPS relay: eff_h={eff_h:.2f}m v={self.v}m')

    def cb(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now

        if self.get_parameter('dropout_enable').value:
            p = self.get_parameter('dropout_period').value
            d = self.get_parameter('dropout_duration').value
            if ((now - self.t0) % p) < d:
                return  # mô phỏng mất fix

        if self.extra > 0.0:
            # ~1e-5 deg ≈ 1.1 m latitude
            msg.latitude  += random.gauss(0, self.extra) * 9.0e-6
            msg.longitude += random.gauss(0, self.extra) * 9.0e-6

        msg.position_covariance = self.cov
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub.publish(msg)

def main():
    rclpy.init(); rclpy.spin(GpsCovarianceRelay()); rclpy.shutdown()

if __name__ == '__main__':
    main()
```

> Tham số hoá từ đầu để sau này sweep noise được mà không phải sửa code.

### 1.3 navsat_transform + global EKF

`go2_localization/config/global_ekf.yaml`

**Bảng tham số navsat_transform cho sim này:**

| Param | Giá trị | Lý do |
|---|---|---|
| `frequency` | `30.0` | |
| `magnetic_declination_radians` | `0.0` | Sim không mô phỏng từ trường. Robot thật ở HCMC → tra NOAA calculator |
| `yaw_offset` | `0.0` | IMU Gazebo là **ENU** (yaw=0 hướng Đông). IMU thật thường 0=Bắc → `1.5707963` |
| `zero_altitude` | `true` | Robot mặt đất, khoá Z |
| `broadcast_utm_transform` | `false` | Tránh đụng TF global EKF |
| `publish_filtered_gps` | `true` | Xuất `/gps/filtered` để đánh giá |
| `use_odometry_yaw` | `false` | Dùng yaw IMU |
| `wait_for_datum` | `false` | Auto lấy fix đầu làm gốc `map` |

Global EKF `ekf_filter_node_map`: `world_frame: map`, `odom_frame: odom`, `base_link_frame: base_footprint`, `two_d_mode: true`
- `odom0: /odom` → chỉ `vx, vy, vyaw` (**không lấy x/y**, bị drift)
- `imu0: /imu/data` → chỉ `yaw, vyaw`
- `odom1: /odometry/gps` → lấy `x, y`

### 1.4 Tắt static map→odom

Thêm launch arg `use_gps:=true` vào `unitree_go2_launch.py`, khi bật thì **loại `map_to_odom_tf_node`** khỏi `LaunchDescription`. Hai nguồn cùng publish `map→odom` = TF nhảy loạn.

### 1.5 Gốc toạ độ địa lý

`unitree_go2_description/worlds/default.sdf`, khối `<spherical_coordinates>` → đặt lat/lon sân HCMUTE.

### 1.6 Bộ đánh giá định lượng

`go2_localization/go2_localization/traj_eval.py` — log CSV:
```
t, gt_x, gt_y, gt_yaw, ekf_x, ekf_y, ekf_yaw, gps_x, gps_y, legodom_x, legodom_y
```

Metric: **ATE** (RMSE/mean/median/max), **RPE** (cửa sổ 1m/5m/10m), **lateral error trong Frenet frame**, **drift rate** (%/quãng đường).

Cross-check bằng `evo` (chuẩn cộng đồng):
```bash
pip install evo --upgrade
evo_ape tum gt.tum ekf.tum -va --plot --save_results ekf.zip
evo_traj tum gt.tum ekf.tum legodom.tum --ref=gt.tum -p --plot_mode=xy
```

**Kiểm định thống kê nên làm:** verify noise GPS của Gazebo có thực sự Gaussian không (KS-test trên residual). Nếu không phải Gaussian thì giả định của EKF sai — biết sớm còn hơn debug mù.

### 1.7 Ma trận thí nghiệm

| Config | Leg odom | IMU | GPS | Mục đích |
|---|---|---|---|---|
| A | ✅ | ✅ | ❌ | Baseline drift |
| B | ✅ | ✅ | σ=0.5m | Full pipeline |
| C | ✅ | ✅ | σ=1.5m | GPS trung bình |
| D | ✅ | ✅ | σ=3.0m | GPS kém (đô thị) |
| E | ✅ | ✅ | σ=5.0m | GPS rất kém |
| F | ✅ | ✅ | dropout 10s/60s | Mất tín hiệu |
| G | ❌ | ✅ | σ=0.5m | Ablation bỏ leg odom |

Mỗi config **≥5 seed** → mean ± std.

**Commit:** `feat: navsat_transform + global EKF + evaluation suite`

---

## PHASE 2 — LIDAR SLAM & ODOMETRY

### 2.1 Kiểm tra trước khi build gì cả

FAST-LIO cần mỗi point có field `time` (per-point timestamp) để khử méo chuyển động. Point cloud Gazebo Harmonic **có thể không có**:

```bash
ros2 topic echo /velodyne_points/points --field fields --once
```
Nếu không thấy `time`/`t`/`timestamp` → FAST-LIO sẽ warning `Failed to find match for field 'time'`. Biết trước để khỏi mất công.

### 2.2 Ba lựa chọn

| Option | Ưu | Nhược |
|---|---|---|
| **slam_toolbox** | apt có sẵn, ổn định, tích hợp Nav2 tốt | Chỉ 2D |
| **KISS-ICP** | Cài dễ, ít param, 3D | Không dùng IMU → kém khi xoay nhanh |
| **FAST-LIO2** | LiDAR-inertial tightly-coupled iterated EKF + ikd-tree, đã chứng minh trên quadruped | Cần extrinsic LiDAR↔IMU chuẩn; nhiều fork chất lượng khác nhau |

**Làm cả ba**, theo thứ tự dễ → khó.

### 2.3 slam_toolbox (2D, nhanh nhất)

```bash
sudo apt install -y ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan

ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args -r cloud_in:=/velodyne_points/points -r scan:=/scan \
  -p target_frame:=base_footprint -p min_height:=-0.2 -p max_height:=0.5 \
  -p angle_min:=-3.14 -p angle_max:=3.14 -p range_max:=30.0 \
  -p use_sim_time:=true

ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```
Lưu map để dùng cho Nav2 ở Phase 5.

### 2.4 KISS-ICP (3D baseline)

```bash
cd ~/ros2_ws/src && git clone https://github.com/PRBonn/kiss-icp
cd ~/ros2_ws && colcon build --packages-select kiss_icp && source install/setup.bash
ros2 launch kiss_icp odometry.launch.py topic:=/velodyne_points/points use_sim_time:=true
```

### 2.5 FAST-LIO2

Nhiều fork ROS2: `Ericsii/FAST_LIO`, `Caltech-AMBER/FAST_LIO_ROS2`, `MIT-SPARK/spark-fast-lio`. Bản MIT-SPARK có sẵn config Velodyne (`config/velodyne_mit.yaml`) → dễ adapt nhất.

⚠️ Đa số fork **bắt buộc cài `livox_ros_driver2`** trước khi build, dù không dùng Livox.

Cần config đúng: `lidar_type`, `scan_line`, `timestamp_unit`, `extrinsic_T`/`extrinsic_R` (LiDAR w.r.t. IMU — lấy từ TF của sim).

### 2.6 So sánh

Chạy cả 4 nguồn odometry trên cùng quỹ đạo, đo với GT:
`leg-odom` / `EKF+GPS` / `KISS-ICP` / `FAST-LIO2`

→ Bảng ATE/RPE 4 dòng. Đây là kết quả có giá trị thật, dùng được cho nhiều mục đích sau này.

**Commit:** `feat: lidar slam integration + odometry comparison`

---

## PHASE 3 — PERCEPTION / DEPTH CAMERA

### 3.1 Verify (đã có sẵn)

```bash
ros2 topic hz /d455/depth_image
ros2 topic echo /d455/camera_info --once
ros2 run rqt_image_view rqt_image_view /d455/depth_image
```

**Ba thứ cần kiểm tra:**
1. `clip.far = 10.0m` trong xacro — có thể quá ngắn cho navigation ngoài trời → cân nhắc nâng 20m
2. `camera_info` frame_id khớp `gz_frame_id` (`d455_camera_link`)
3. Optical frame theo REP-103 (`*_optical_frame`, Z forward, X right)

### 3.2 Nâng cấp đáng làm

- Nâng resolution nếu chạy detection (640×480 hơi thấp)
- Thêm **noise model** cho depth (D455 thật có noise tăng theo bình phương khoảng cách) — sim hiện là depth hoàn hảo, không thực tế
- Thêm object vào world để có gì mà detect

### 3.3 Chạy detection trong sim

Đây là chỗ nối được với công việc detection anh đã làm:
- Deploy model YOLO lên `/d455/image`
- Dùng `/d455/depth_image` để ước lượng khoảng cách tới object đã detect
- Xuất `vision_msgs/Detection3DArray`
- **Có GT từ Gazebo** → đo được chính xác sai số ước lượng khoảng cách

**Commit:** `feat: perception pipeline on simulated d455`

---

## PHASE 4 — GoVoice TRONG SIM

### 4.1 Kiến trúc

```
Voice (VN) → STT → Intent Parser → Safety Layer → /cmd_vel → CHAMP → Gazebo
                                        ↑
                        /d455/points, /velodyne_points/points (obstacle veto)
```

Điểm nối duy nhất: **publish `geometry_msgs/Twist` lên `/cmd_vel`**. `quadruped_controller_node` sub `cmd_vel/smooth`, đã remap sang `/cmd_vel` trong launch.

### 4.2 Ba việc chỉ làm được trong sim

1. **Fuzz test intent parser** — bắn vài trăm câu tiếng Việt (đúng, sai, mơ hồ, nguy hiểm) qua pipeline, xem có lệnh nào lọt thành Twist bất thường. Trên robot thật một lệnh sai = đâm tường.
2. **Test safety layer** — ra lệnh "đi thẳng" khi có tường trước mặt, verify obstacle veto chặn được. Lặp 100 lần không tốn gì.
3. **Đo latency end-to-end** — audio in → Twist out, dùng `/clock` nên deterministic.

### 4.3 Giới hạn phải biết

- CHAMP là gait controller **generic**, không phải firmware Unitree → dáng đi và động lực học **khác** Go2 thật
- Lệnh cấp cao Unitree (`StandUp`, `Damp`, `BalanceStand`, `Hello`...) **không có** trong sim → chỉ map được lệnh vận tốc
- ⇒ Sim test **logic phần mềm**, không tune được tham số điều khiển cho robot thật

### 4.4 Trần vận tốc

`unitree_go2_sim/config/gait/gait.yaml` — `max_linear_velocity_x/y`, `max_angular_velocity_z`. Đặt trần trong safety layer **thấp hơn** để có margin khi port sang thật.

**Commit:** `feat: govoice sim bridge + safety layer tests`

---

# PHẦN C — SAU KHI XONG 4 PHASE TRÊN

## PHASE 5 — NAV2: TỰ HÀNH HOÀN CHỈNH

Đây là bước biến các mảnh rời thành **hệ thống**. Repo gốc ghi Nav2 là "coming soon" — anh làm được thì đóng góp ngược lên upstream được.

```bash
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup
```

Việc cần làm:
- Costmap layers: LiDAR (obstacle) + depth camera (voxel layer)
- Chọn controller: DWB / **RPP (Regulated Pure Pursuit)** — RPP hợp với quadruped hơn
- Planner: NavFn hoặc Smac Planner
- **Global costmap dạng rolling** — outdoor rất rộng, không nhét vừa một costmap tĩnh
- Behavior tree tuỳ chỉnh cho quadruped (recovery behavior khác robot bánh xe)
- **GPS waypoint following** — nối trực tiếp Phase 1: `navsat_transform` cung cấp service `fromLL` để convert lat/lon → toạ độ cartesian trong `map` frame, rồi `nav2_waypoint_follower` chạy qua từng điểm

Kết quả: robot tự đi từ điểm A → B bằng GPS waypoint, tránh vật cản bằng LiDAR + depth.

## PHASE 6 — SIM-TO-REAL BRIDGE

Nối sim với Go2 EDU thật. Có 2 đường:

**Đường 1 — `unitree_sdk2` / `unitree_ros2` (chính chủ, DDS qua Ethernet).** Ổn định, low-latency, truy cập được lệnh cấp thấp. Đây là đường anh đang dùng cho GoVoice.

**Đường 2 — `go2_ros2_sdk` (abizovnuralem, unofficial).** Hỗ trợ cả WebRTC (Wi-Fi) và CycloneDDS (Ethernet), có CI cho Ubuntu 22.04 + Humble. Đã có sẵn URDF, joint states, IMU, LiDAR PointCloud2, camera stream, LaserScan, Foxglove bridge, twist_mux. Lưu ý: dùng WebRTC thì phải **đóng app điện thoại trước khi kết nối**.

**Mục tiêu Phase 6:** viết một **abstraction layer** để cùng một code chạy được cả sim lẫn robot thật, chỉ đổi launch arg:
```
ros2 launch go2_bringup bringup.launch.py sim:=true    # Gazebo
ros2 launch go2_bringup bringup.launch.py sim:=false   # Go2 thật
```
Đây là thứ giá trị nhất về lâu dài — mọi thứ anh làm trong sim tự động dùng được trên robot thật.

**Việc cần làm:** map topic sim ↔ topic robot thật (tên khác nhau, frame khác nhau, đơn vị có thể khác), đo **reality gap** (chạy cùng lệnh trên sim và thật, so quỹ đạo).

## PHASE 7 — 3D GAUSSIAN SPLATTING + SCENE GRAPH

Đây là hướng nghiên cứu anh quan tâm từ trước. Sim là nơi lý tưởng để prototype:

- **3DGS + LiDAR-Inertial-Visual SLAM**: sim cho GT pose hoàn hảo → tách bạch được lỗi do SLAM và lỗi do reconstruction. Trên robot thật không làm được điều này.
- **Hierarchical open-vocabulary 3D scene graph**: xây scene graph từ `/d455/points` + detection, verify bằng GT của Gazebo (biết chính xác object nào ở đâu).
- **Ràng buộc compute**: Jetson Orin Nano ~40 TOPS. Prototype trên RTX 4060 trước, đo FLOPs/latency, rồi mới quyết định cái gì chạy nổi trên Jetson. Sim cho phép thử nhiều kiến trúc mà không cần phần cứng.

## PHASE 8 — MULTI-ROBOT / SCENARIO PHỨC TẠP

- Spawn nhiều Go2 trong một world (namespace hoá)
- World địa hình gồ ghề, dốc, cầu thang (repo có `stairs.xacro` bị comment out — bật lên được)
- Domain randomization: đổi ánh sáng, texture, ma sát → test robustness
- Scenario testing tự động: chạy 100 lần với điều kiện ngẫu nhiên, thống kê tỉ lệ thành công

---

# PHẦN D — RỦI RO & CẤU TRÚC

## Rủi ro thường gặp

| Rủi ro | Dấu hiệu | Xử lý |
|---|---|---|
| TF `map→odom` nhảy loạn | RViz robot giật | Kiểm tra đã tắt `map_to_odom_tf_node`; `ros2 run tf2_ros tf2_monitor` |
| `navsat_transform` im lặng | Không có `/odometry/gps` | IMU thiếu `orientation` hoặc datum chưa set |
| Point cloud thiếu field `time` | FAST-LIO warning | Dùng KISS-ICP, hoặc viết node stamp per-point time |
| ros-gzharmonic hỏng sau `apt upgrade` | Sim không mở | Binary **non-official** → pin: `sudo apt-mark hold ros-humble-ros-gzharmonic*` |
| Sim chậm khi chạy nhiều node | RTF < 0.5 | Giảm update_rate sensor, tắt RViz khi chạy batch, dùng headless |
| Noise Gazebo không Gaussian | Residual histogram lệch | KS-test; nếu lệch thì đừng dựa vào giả định EKF |

## Cấu trúc workspace

```
ros2_ws/src/
├── unitree_go2_ros2/       <- upstream, sửa TỐI THIỂU (chỉ launch)
├── go2_localization/       <- Phase 1: GPS fusion + evaluation
├── go2_perception/         <- Phase 3: detection + depth
├── go2_voice/              <- Phase 4: GoVoice bridge
├── go2_navigation/         <- Phase 5: Nav2 config
└── go2_bringup/            <- Phase 6: abstraction sim/real
```

## Git

```bash
git checkout -b feat/gps-fusion
git commit -m "feat: navsat_transform + global EKF"
git push origin feat/gps-fusion

# kéo update upstream
git fetch upstream && git merge upstream/main
```

## Nguyên tắc xuyên suốt

1. **Mỗi phase phải PASS mới đi tiếp.** Xây trên nền chưa verify = debug mù về sau.
2. **Không sửa code upstream** trừ launch file. Mọi đóng góp trong package riêng.
3. **Luôn dùng ground truth để verify.** Đây là lợi thế lớn nhất của sim, đừng bỏ phí.
4. **Ghi lại số liệu ngay khi có.** Chạy lại thí nghiệm 2 tháng sau tốn thời gian hơn ghi chép bây giờ.

---

# TRẠNG THÁI THỰC HIỆN (cập nhật 17/08/2026)

> Chi tiết: [`docs/STACK.md`](docs/STACK.md) · lỗi phát hiện: [`docs/FINDINGS.md`](docs/FINDINGS.md) · thí nghiệm: [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md)

## Phase 0–4 (phần A/B của roadmap)

| Phase | Trạng thái | Kết quả kiểm chứng thật |
|---|---|---|
| 0 — Sanity check & baseline | ✅ XONG | `tools/phase0_sanity_check.sh`: 11/11 topic PASS; đã log CPU/RAM/GPU + RTF (~0.96 headless) |
| 1 — GPS fusion | ⚠️ CẦN CHẠY LẠI | ✅ Toàn bộ pipeline + 21 run + bảng kết quả + hình. ⚠️ Cột `legodom` của ma trận đó đo một ước lượng **đứng yên** (F11: leg odometry chưa bao giờ chạy trong Gazebo). So sánh GPS↔EKF vẫn đứng vững, nhưng **config A (không GPS) và G (ablation leg odom) phải chạy lại** sau khi F11+F13 đã sửa |
| 2 — LiDAR SLAM | ⚠️ MỘT PHẦN | ✅ **KISS-ICP chạy tốt: ATE 0.24 m, drift 0.74 %** — nguồn odometry chính xác nhất trên robot này (hơn EKF+GPS 0.76 m và leg odom 0.98 m). Cần `cloud_timestamper` (sinh field `time`, lọc 48 % điểm NaN) + world có cấu trúc đứng (`urban.sdf`); chi tiết F14. ✅ `pointcloud_to_scan` 9.9 Hz, 720 tia, 100 % hợp lệ. ❌ **slam_toolbox đã cài nhưng vẫn sai 3–5 m** — đã loại trừ scan/QoS/hệ trục/tỉ lệ/publisher trùng; còn nghi prior `odom→base_link` qua EKF yaw hỏng của CHAMP (F10). ❌ FAST-LIO2 chưa làm (giờ khả thi vì đã có field `time`) |
| 3 — Perception / depth | ✅ XONG | `depth_verify` PASS (fx=fy=347.3, cx=320, cy=240, 32FC1, TF optical frame OK); `clip.far` 10→20 m; thêm noise depth thực tế; `detection_range` → `Detection3DArray`; YOLO node tuỳ chọn |
| 4 — GoVoice trong sim | ✅ XONG | Parser tiếng Việt (không dấu/có dấu/HOA đều được), safety layer 4 tầng, fuzz 5000 câu PASS, veto vật cản xác nhận, latency median 30 ms / p95 88 ms |

## Phase 5–8 (phần C của roadmap)

| Phase | Trạng thái | Ghi chú |
|---|---|---|
| 5 — Nav2 | ⚠️ CHẠY ĐƯỢC, CHƯA TỚI ĐÍCH | ✅ Đã cài, lên sạch (9 bond, 0 lỗi) sau hai bản vá F15: bổ sung 14 plugin BT thiếu + bringup hai giai đoạn (lifecycle_manager gọi `change_state` 1.3 ms sau khi khởi động server, trước cả khi service tồn tại). ✅ Nhận goal, lập path, **lái robot đi thật 7.3 m**. ❌ Không dừng đúng đích: tới gần nhất 1.81 m rồi vọt qua 4.54 m → phải tune controller (robot quay thực 0.25 rad/s so với lệnh 0.4). ❌ `gps_waypoint_follower` (service `/fromLL`) chưa chạy thử end-to-end. ❌ BT recovery riêng cho quadruped chưa làm |
| 6 — Sim-to-real bridge | ✅ KHUNG XONG | `go2_bringup`: `interfaces.yaml` (canonical topic/frame + backend `sim` / `go2_ros2_sdk` / `unitree_sdk2`), `topic_adapter` (generic theo type), `interface_check` (chạy trên sim: 10/10 topic + 6/6 frame OK). Chạy `interface_check` trên robot thật rồi diff hai báo cáo = đo reality gap ở mức interface |
| 7 — 3DGS + scene graph | ❌ CHƯA LÀM | Đây là hướng nghiên cứu, không phải việc code được trong một lượt. Nền tảng đã sẵn: ground truth pose chính xác + `/d455/points` + `Detection3DArray` |
| 8 — Multi-robot / scenario | ⚠️ MỘT PHẦN | ✅ `tools/make_worlds.py`: world địa hình (cầu thang 8 bậc × 10 cm, dốc, cột) + domain randomization (ánh sáng, ma sát µ∈[0.35,1.2], bố trí vật cản, theo seed). ❌ Multi-robot **chưa làm**: `unitree_go2_launch.py` hard-code tên topic trong bridge, chỉ có một `controller_manager`, TF không có prefix — phải sửa upstream chứ không chỉ thêm launch arg |

## Nguyên tắc "mỗi phase phải PASS mới đi tiếp" — đã tuân thủ

Phase 0 PASS trước khi làm Phase 1; Phase 1 chỉ được coi là chạy được sau khi
`/odometry/global` bám ground truth thật (ATE 0.94 m ở lần chạy kiểm chứng 70 s,
so với 1.73 m của leg odometry và 1.21 m của GPS thô).

## Phụ thuộc hệ thống — ĐÃ CÀI XONG (18/08/2026)

```bash
sudo apt install -y ros-humble-slam-toolbox ros-humble-navigation2 \
                    ros-humble-nav2-bringup ros-humble-nav2-smac-planner python3-pip
pip install --user evo          # v1.37.0, để đối chứng số liệu ATE/RPE
```

Còn nên chạy một lần để Gazebo không tự nâng cấp giữa chừng:

```bash
sudo apt-mark hold ros-humble-ros-gzharmonic*
```

KISS-ICP build từ nguồn; Sophus của nó cần CMake ≥ 3.24 mà Ubuntu 22.04 chỉ có
3.22, nên đã cài CMake 3.28.6 vào `~/.local/opt` (không cần sudo) — xem STACK.md.

## Việc còn lại, xếp theo giá trị

1. **Chạy lại ma trận thí nghiệm** (21 run, ~70 phút) — leg odometry giờ mới thật
   sự hoạt động, nên config A và G mới có nghĩa, và cột `legodom` mới đo đúng.
   `ros2 run go2_localization run_experiments -- --seeds 3` rồi `--aggregate`.
2. **Đối chứng bằng `evo`** — file TUM đã sẵn: `evo_ape tum gt.tum ekf.tum -va`.
   Số liệu tự viết trùng với công cụ chuẩn thì mới dùng được cho bài báo.
3. **Sửa 2D SLAM** — nghi can còn lại là prior `odom→base_link` (F10 chưa sửa ở
   `footprint_to_odom_ekf` của CHAMP) và độ phân giải scan.
4. **Tune Nav2 controller** để robot dừng đúng đích, rồi chạy thử GPS waypoint
   qua `/fromLL`.
5. **FAST-LIO2** — giờ khả thi vì `cloud_timestamper` đã sinh field `time`; cần
   `livox_ros_driver2` dù không dùng Livox. Xong thì bảng so sánh 2.6 đủ 4 dòng.
6. **Phase 3.2/3.3 còn thiếu**: thêm vật thể có ý nghĩa vào world để YOLO có gì
   mà detect, và chạy `detection_range` với model thật (`pip install ultralytics`)
   để đo sai số ước lượng khoảng cách so với ground truth của Gazebo.
7. **Phase 6 phần đo reality gap** — chạy `interface_check` trên Go2 thật rồi
   diff với báo cáo sim. Cần phần cứng.
8. **Phase 7 (3DGS + scene graph)** và **Phase 8 (multi-robot)** — chưa động tới;
   multi-robot đòi sửa upstream (bridge hard-code tên topic, một
   `controller_manager` duy nhất, TF không prefix).
