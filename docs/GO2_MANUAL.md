# Sổ tay Go2 — bản tóm tắt đã đối chiếu với robot thật

Nguồn: *Sách hướng dẫn sử dụng robot 4 chân tự hành* (ĐH Công nghệ Kỹ thuật
TP.HCM, 3/2026, 94 trang, file `12.D SÁCH HƯỚNG DẪN SỬ DỤNG ROBOT 4 CHÂN.pdf`).
File này thay cho việc đọc lại PDF. Không cần mở PDF trừ khi cần hình minh hoạ.

**Đọc mục 0 trước.** Phần lớn chương 3, 5, 7 của sách chép từ tài liệu driver
MYBOTSHOP (`qre_go2`) — một stack **không được cài** trên con Go2 của dự án này.
Lệnh trong các chương đó chạy nguyên văn sẽ không có gì xảy ra.

---

## 0. Cái gì trong sách đúng với con chó này (kiểm tra qua SSH, 2026-09-11)

| Sách nói | Thực tế trên robot | Hệ quả |
|---|---|---|
| Driver `qre_go2` ở `~/ros2_ws`, `/opt/mybotshop`, `sudo service ros2 status` | **Không có**, không có service `ros2` | Mọi lệnh `ros2 launch go2_bringup/go2_navigation/go2_viz ...` (ch.3, 5) không tồn tại |
| Webserver `http://192.168.123.18:9000` (admin / mybotshop) | **Không có** gì lắng nghe cổng 9000 | Bỏ qua mục 7.3 |
| Wrapper chạy `ROS_DOMAIN_ID=10` | Unitree DDS ở **domain 0**; bridge của dự án dùng domain 1 | Xem [FINDINGS F21](FINDINGS.md) |
| Tránh vật cản bằng Livox Mid-360 (5.5) | **Không gắn Mid-360** (`192.168.123.20` không ping được) | Chỉ có L1 LiDAR ở đầu |
| Service `/go2/modes` (`go2_srvs/srv/Go2Modes`) cho đứng/ngồi/damp (4.5) | Không có (thuộc `qre_go2`) | Dùng `rt/api/sport/request` qua `unitree_sdk2py` |
| Camera gimbal ZT30 (7.2) | Không có | Bỏ qua |
| Jetson `192.168.123.18`, user `unitree`, pass `123` | **Đúng.** Qua Wi-Fi robot còn có IP riêng (vd. `10.173.122.245`), key `~/.ssh/go2_key` | |
| Board chính `192.168.123.161` | Đúng, nhưng **không mở SSH** | Map của app nằm ở đây, chỉ đọc được qua DDS |

Máy Jetson: Ubuntu 20.04, JetPack R35.3.1, ROS 2 Foxy + CycloneDDS (`~/cyclonedds_ws`).

---

## 1. Model và thông số

| | AIR | PRO | EDU (con của dự án) |
|---|---|---|---|
| Tốc độ | 0–2.5 m/s | 0–3.5 m/s | 0–3.7 m/s (đỉnh ~5 m/s) |
| Leo dốc / bậc | 30° / 15 cm | 40° / 16 cm | 40° / 16 cm |
| Tải | ~7 kg (max 10) | ~8 kg (max 10) | ~8 kg (max 10) |
| Máy tính phụ | — | — | Jetson Orin (Nano 40 TOPS / NX 100 TOPS) |
| Pin tiêu chuẩn | 8000 mAh | 8000 mAh | 15000 mAh (2–4 h) |
| Riêng EDU | | | cảm biến lực bàn chân, camera sâu, SDK2 |

Chung: 70×31×40 cm khi đứng, 76×31×20 cm khi nằm, ~15 kg, 28–33.6 V, mô-men
khớp đỉnh 45 N·m, Wi-Fi 6 / BT / 4G.

**Pin:** BT2-05 8000 mAh 29.6 V (1–2 h); BT2-06 15000 mAh 28.8 V (3–5 h).
Sạc thường 34 V 3.5 A (~2 h / ~4 h), sạc nhanh 33.6 V 9 A (~0.8 h / ~1.5 h).

**Cảm biến:**

- **L1 LiDAR** (đầu, mọi bản): 360°×90°, 21 600 điểm/s, tầm gần tối thiểu
  0.05 m, 905 nm, 12 V. Trên robot: `rt/utlidar/cloud` 15.6 Hz có trường
  `time` từng điểm — xem [F21](FINDINGS.md).
- Camera đầu: 120° FOV, 720p/1080p @15 fps.
- **D435i** (EDU): 86°×57°, 1280×720@30 / 848×480@90, tầm gần 0.105 m.
  Trên con này đang chạy USB 2.1 → màu chỉ ~8 Hz (F21).
- Mid-360 (tuỳ chọn): 360°×(−7°..+52°). Hesai XT16: 360°×±15°.
  Mid-360 trong hệ IMU thân: (0.187, 0, 0.0803), nghiêng 13° quanh Y.
  XT16: (0.171, 0, 0.0908), không xoay.

**Cổng trên thân:** BAT XT30U-F (vào 16–45 V, cho phép chạy bằng nguồn ngoài
30 V/20 A; ra 12 V/3 A + 5 V/3 A), M8 (Gigabit + 12 V/2 A cho radar), RJ45
Gigabit, USB-A, USB-C (DP 1.4), GH1.25-4pin.

---

## 2. Quy ước động học

- Chân: **0 = FR, 1 = FL, 2 = RR, 3 = RL**. Khớp: 0 = hông, 1 = đùi, 2 = cẳng.
  Trục khớp hông là X, đùi và cẳng là Y. Thứ tự này khớp `JOINT_NAMES` trong
  [go2_hardware_bridge.py](../go2_bringup/scripts/go2_hardware_bridge.py).
- Giới hạn: hông ±48°; đùi trước −200°..+90°, đùi sau −260°..+30°;
  cẳng −156°..−48°.
- Quaternion trong `LowState`/`SportModeState` theo thứ tự **w, x, y, z**.

---

## 3. Đèn trên đầu

| Đèn | Nghĩa |
|---|---|
| Xanh lục nháy | Đang khởi động |
| Xanh lục sáng | Sẵn sàng, tránh vật cản **BẬT** |
| Xanh lam sáng | Tránh vật cản **TẮT** |
| Vàng sáng | Chế độ đo khoảng cách |
| Tím sáng | Đang bám theo người |
| Xanh lam nháy chậm | Đang hiệu chuẩn động cơ + IMU |
| Vàng nháy chậm | Pin yếu — tự nằm xuống trong 10 phút |
| Đỏ nháy chậm | Lỗi hệ thống / phần cứng |
| Đỏ nháy nhanh | Hiệu chuẩn động cơ + IMU thất bại |
| Trắng | Đèn rọi đang bật |

Ưu tiên khi nhiều chế độ: bám người → đo khoảng cách → tắt tránh vật cản.

---

## 4. Tay cầm (handheld remote)

Cần trái: tiến/lùi, đi ngang. Cần phải: trái/phải = xoay tại chỗ, lên/xuống = ngẩng/cúi.

| Thao tác | Phím |
|---|---|
| **Dừng khẩn cấp (damping)** | giữ L2 + B |
| Khoá đứng / nằm xuống (bấm 2 lần để đứng dậy) | giữ L2 + A |
| Tự đứng dậy sau khi ngã | giữ L2 + X |
| Mở khoá / dáng mặc định (trot) | START |
| Đứng tĩnh (pose) | SELECT |
| Chạy nhanh | giữ L2 + START |
| Dáng thường (nhấc chân cao) | giữ L1 + START |
| Dáng cổ điển / đi tự do | giữ RIGHT / LEFT + START |
| Chế độ bền | giữ L1 + SELECT |
| Bật / tắt tránh vật cản | X / giữ Y 3 s |
| Đèn rọi | L2 + SELECT |
| Free avoid / cross step | nháy đúp A / nháy đúp B |
| Vươn vai, bắt tay, thả tim | giữ R2 + A / B / Y |
| Chào | giữ L1 + A |
| Nhảy tới, ngồi, vồ | giữ R1 + A / B / X |
| Dance 1 / 2 | giữ L1 + B / X |
| Trồng cây chuối trước / sau | nháy đúp R1 / R2 (không giữ quá 30 s) |

**Companion remote (đeo hông):** đeo bên phải, đứng bên trái robot, cùng hướng.
M ×2 = bám chậm (≤1.5 m/s), M ×2 lần nữa = bám nhanh (≤3 m/s), M ×1 = thôi bám.
L2 ×2 bật tránh vật cản, L2 ×1 tắt. P ×2 = đổi đứng/giảm chấn/ngồi; giữ P 1 s
khi bị lật để đứng dậy. Cao độ cho phép: −10..+120 cm so với đầu robot.

**App:** không dùng app và tay cầm cùng lúc. Ba chế độ General / Advanced / AI.
FUNCTION → Programming là lập trình kéo thả có mô phỏng 3D.

---

## 5. Khởi động, tắt, an toàn

- Khởi động: bấm-nhả nút nguồn một lần, rồi giữ ~5 s đến khi đèn sáng liên tục;
  ~30 s sau robot tự đứng. Tay cầm bật cùng cách.
- **Luôn cho nằm xuống trước khi tắt nguồn** — tắt khi đang đứng là đổ sập.
- Không nhấc robot khi đã bật nguồn; không đá hoặc đẩy mạnh.
- Dưới 40 % pin thì dừng. Không sạc ngay sau khi chạy (đợi nguội, sạc ở 5–40 °C).
  Tắt pin trước khi cắm/rút. Vận chuyển ở ~65 %; cất lâu thì giữ ~70 %.
- Chạy ở 5–35 °C, không nước, không bụi, không sỏi; giữ 2 m với người và vật.
- Có phụ kiện trên lưng (LiDAR, dock) thì **không** cho lộn ngang (side roll).
  Có tay máy thì tránh "wallow".

---

## 6. Mạng và SDK

| Địa chỉ | Máy | User / pass |
|---|---|---|
| 192.168.123.161 | Board chính (MCU, motion control) | không SSH |
| 192.168.123.18 | Jetson (dock PC) | `unitree` / `123` |
| 192.168.123.20 | Mid-360 (nếu có gắn) | — |

Nối dây LAN: đặt IP tĩnh máy mình `192.168.123.51/24`, rồi `ssh unitree@192.168.123.18`.

Kiến trúc SDK2 (đúng với robot này):

- Mức thấp: `rt/lowcmd` (`LowCmd_`: mode, q, dq, tau, kp, kd cho 12 động cơ, có CRC)
  và `rt/lowstate` (IMU, motor, lực bàn chân, pin). Muốn điều khiển mức thấp phải
  tắt `sport_mode` bằng `MotionSwitcherClient` trước — nếu không hai tầng giành nhau.
- Mức cao: request/response trên `rt/api/sport/request` (đứng, đi theo vận tốc…).
- CycloneDDS **0.10.x** là bắt buộc; interface mạng phải đúng trong cấu hình Cyclone.
  Không source môi trường ROS trước khi chạy tool của SDK2 (xung đột thư viện).

---

## 7. Bản đồ và điều hướng — sách nói gì, và nó có áp dụng không

Sách mô tả **ba** đường, chỉ một đường dùng được trên con này:

1. **`go2_navigation` của MYBOTSHOP** (`slam.launch.py`, `map_navi.launch.py`,
   map `.pgm/.yaml` trong `~/ros2_ws/src/go2_navigation/maps/`, 2D Pose Estimate
   rồi 2D Goal Pose trong RViz). **Không cài trên robot này.**
   Mẹo đáng giữ lại: khi dựng map đi ~0.2 m/s, tránh cua gắt.

2. **Dịch vụ `slam_operate` của Unitree** (không có trong sách, lấy từ
   support.unitree.com — *SLAM and Navigation service*): API qua `rt/api/slam_operate`,
   1801 bắt đầu dựng map, 1802 kết thúc (lưu `.pcd`), 1804 đặt pose ban đầu
   (x, y, z, q_x..q_w, đường dẫn pcd), 1102 đi tới pose (`targetPose` + `mode`
   0 = vòng qua / 1 = dừng khi gặp vật + `speed` 0.2–1.0 m/s, tối đa 10 m, đi thẳng),
   1201/1202 tạm dừng/tiếp tục, 1901 đóng. Trạng thái trên `rt/slam_info`
   (`pos_info`, `ctrl_info`) và `rt/slam_key_info` (`task_result`).
   **Chỉ chạy với EDU có Mid-360 hoặc XT16 và module `/unitree/module/unitree_slam`**
   — robot này không có cả hai.

3. **Tính năng map trong app Unitree Go** (L1 LiDAR, chạy trên board chính,
   gọi là `uslam`). Đây là cái đã dùng để dựng map `test`. Sách chỉ nhắc một câu
   ("tạo bản đồ đám mây điểm 3D và thiết lập đường dẫn điều hướng"). Trên DDS nó lộ ra:
   `rt/uslam/client_command` (String, lệnh), `rt/uslam/server_log`,
   `rt/uslam/cloud_map`, `rt/uslam/frontend/odom`, `rt/uslam/localization/odom`,
   `rt/uslam/navigation/global_path`, `rt/uslam/localization/cloud_world`.
   Bộ lệnh của `client_command` **không có tài liệu** — phải ghi lại từ app.

---

## 8. Phần không có giá trị kỹ thuật

Chương 6 (LLM "BenBen", AI locomotion, RL, lập trình khối, unitree_il_lerobot)
là văn mô tả, không có lệnh hay thông số nào dùng được. Đáng nhớ duy nhất: wake
word "Hey Benben", lệnh cục bộ (âm lượng, dance, lock/unlock, move forward,
climbing mode, shake hand) xử lý trên robot không cần mạng.
