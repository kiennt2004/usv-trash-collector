# USV Autonomous Trash-Collection Project Rules (ROS 2 Jazzy)

Các quy tắc bất biến dưới đây áp dụng cho toàn bộ workspace `~/ros2_ws`. (Có thể chỉnh sửa hoặc gỡ bỏ bất kỳ mục nào khi cần.)

## 1. Môi trường & Đồ họa (WSL2 + iGPU AMD)
- **ROS 2:** Sử dụng **ROS 2 Jazzy Jalisco** (`/opt/ros/jazzy`), build bằng `colcon build`.
- **Mô phỏng:** Sử dụng **Gazebo Harmonic (v8.15.0)** + `ros-jazzy-ros-gz`.
- **Đồ họa iGPU AMD:** Luôn tắt bóng đổ trong file `.sdf` (`<shadows>false</shadows>`) để tránh treo/lỗi render trên WSLg với iGPU AMD Radeon.

## 2. Kiến trúc Bộ não kép (Dual-Brain — Raspberry Pi 5 + STM32F407VET6)
- **Tầng thấp (STM32F407VET6 + FreeRTOS + MAVLink 2):** Đọc `MPU6050 + QMC5883L` (`I2C1`, có bù nghiêng) gửi `ATTITUDE` (`50 Hz`) lên Pi 5; nhận `MANUAL_CONTROL` (`USART2` DMA `460800 bps`) trộn vi sai chuẩn FLU (`left = fwd - turn`, `right = fwd + turn`), xuất PWM `TIM1` lái 2 cầu H `BTS7960` (`VCC` logic `3.3V`), điều khiển Servo `PB0` & Relay RC `PE2`, và giám sát Watchdog cứng `350 ms` khóa chân `PE0`.
- **Tầng cao (Raspberry Pi 5 / ROS 2 Jazzy):** Giao tiếp STM32 qua cầu nối nhẹ `pymavlink` (`stm32_mavlink_bridge_node.py`, ép `MAVLINK20=1`, không dùng `mavros`), hợp nhất IMU/La bàn + GPS bằng `robot_localization` (`ekf_usv_stm32.yaml`, `two_d_mode: true`), và chạy Nav2 / `C*` / `IACO` / `ILOS + MRPP`. *(Cấu hình Pixhawk 6C + MAVROS cũ được giữ lại làm phương án dự phòng).*
- **Giao tiếp vận tốc:** Giữ `enable_stamped_cmd_vel: false` để xuất `geometry_msgs/msg/Twist` chuẩn sang `stm32_mavlink_bridge` và Gazebo.

## 3. Chuẩn tọa độ & Cảm biến
- **Hệ trục tọa độ (1 nguồn chân lý duy nhất):** Toàn bộ tầng ROS 2 (`Nav2`, `EKF`, `guidance_node`, `mission_manager`, Camera AI) tuân thủ chuẩn **ROS REP-103 FLU / ENU** (`+X` mũi tàu, `+Y` mạn trái, `+Z` lên, `+Yaw` quay trái CCW). **Chỉ duy nhất** `stm32_mavlink_bridge_node.py` thực hiện chuyển đổi `FLU/ENU <-> FRD/NED` sang STM32 `Rev C4` (`usv_core.c` / `gy85.c`); tuyệt đối không đảo dấu rải rác ở các node khác.
- **Cảm biến:** Không sử dụng LiDAR. Dùng Camera Module 3 gắn trên cơ cấu xoay Servo (`ST3215` bus UART hoặc `DS3218 270°` qua STM32 `TIM3_CH3`, `-120°` ↔ `+120°`, `pan_angle_rad > 0` quay trái). Camera AI nhận diện rác & người (`CLASS_TRASH`, `CLASS_PERSON`), còn bờ và vật cản nổi báo qua chuỗi điểm `ShorelineContour` (`CONTOUR_SHORE` / `CONTOUR_OBSTACLE`).

## 4. Thông số thân tàu thực tế
- **Kích thước (Dài × Rộng × Cao):** `0.55 m × 0.32 m × 0.20 m` (thay cho mẫu Catamaran `2.7 m × 1.4 m` trước đây).
- **Khối lượng:** `2.65 kg`.
- Mọi cấu hình footprint, mô phỏng vật lý Gazebo (`canal_usv.sdf`), và kiểm tra va chạm trên Costmap phải bám theo kích thước `0.55 m × 0.32 m` này.

## 5. Quy trình kiểm chứng
- Sau mỗi lần tạo mới hoặc chỉnh sửa package, bắt buộc chạy `colcon build` (và kiểm tra `ros2 pkg list` / `ros2 interface show` nếu có) để xác nhận không có lỗi biên dịch trước khi kết thúc.

## 6. Kiến trúc Quy hoạch Lộ trình & Máy Trạng Thái Thu Gom (Đã bỏ COP & RRT-Connect)
- **Pha 1 — Quét khảo sát kết hợp thu gom bằng `C* Coverage`:**
  - Quét phủ 100% diện tích vùng nước theo Boustrophedon, đồng thời ghi nhận dữ liệu thống kê rác lên `map`: **vị trí $(x, y)$**, **thời gian xuất hiện (`timestamp`)**, và **tần suất xuất hiện ($W_j$)**.
  - Trong lúc `C*` đang quét, nếu Camera AI phát hiện rác thì **tạm dừng `C*` và thu gom ngay lập tức** (gọi **IACO Tầng 2** nếu đa điểm, hoặc bám trực tiếp nếu đơn điểm).
- **Pha 2 — Tối ưu hóa tuần tra bằng `IACO` 2 tầng (sau khi `C*` phủ hết 100% map):**
  - **IACO Tầng 1 (Vĩ mô / Global Hotspot Patrol):** Chạy trên tập các điểm nóng rác toàn bản đồ với Heuristic $\eta_{ij} = W_j / D_{ij}$ để lập tuyến tuần tra vĩ mô.
  - **IACO Tầng 2 (Vi mô / Local Multi-Trash Collection):** Kích hoạt tức thời (cả ở Pha 1 lẫn Pha 2) khi Camera AI phát hiện đa điểm rác trong khung hình, giải nhanh lộ trình cục bộ (`< 40 ms` bằng NumPy) kết hợp `SmacPlannerHybrid` / Visual Servoing để thu gom.
- **Quy tắc Dừng & Quét Xác nhận 360° tại chỗ sau thu gom (`POST_CAPTURE_360_SCAN`):**
  - Sau mỗi đợt vớt xong rác, thuyền **bắt buộc dừng tại chỗ (`v = 0`)** và xoay quét kiểm tra đủ **360° quanh thuyền** (do rác thường tụ thành ổ, chạy đi ngay sẽ lọt vào điểm mù hoặc phải vòng quay đầu khó khăn).
  - Nếu quét 360° phát hiện còn rác sót quanh thuyền $\rightarrow$ tiếp tục thu gom ngay tại chỗ (IACO Tầng 2 / Visual Servoing) và lặp lại kiểm tra; chỉ khi quét 360° xác nhận sạch rác ($N_{\text{trash}} = 0$) mới quay lại tiếp tục lộ trình `C* Coverage` (Pha 1) hoặc `IACO Tầng 1` (Pha 2).

## 7. Phong cách Code & Quy ước Làm việc
- **Tách lõi toán học (`Core`) khỏi vỏ ROS 2 (`Node`):** Các thuật toán/bộ điều khiển (`GuidanceLawCore`, `Stm32BridgeCore`, `PerceptionBridgeCore`, `iaco_solver`, `cstar_coverage`, `trash_registry`) viết bằng Python thuần (không phụ thuộc `rclpy` hay `numpy`) để chạy `pytest` độc lập trong 1–2 giây.
- **Tên biến & tham số luôn kèm đơn vị:** Bắt buộc giữ hậu tố `_m`, `_rad`, `_deg`, `_sec`, `_hz`, `_mps` (ví dụ `lookahead_fwd_m`, `pan_angle_rad`, `cmd_timeout_sec`) để tránh nhầm đơn vị.
- **Không hardcode tham số tinh chỉnh ngoài hồ:** Mọi hệ số (`kp`, `kd`, `vx_max`, `r_min`, `yaw_declination`) phải khai báo qua ROS parameter hoặc file `.yaml`.
- **Chỉ sửa trong `src/` & quy ước Git:** Không sửa file trong `build/` hay `install/`. Ghi `ros2 bag` bằng `scripts/record_usv_bag.sh` khi chạy thử, và commit sau mỗi mốc xanh test theo tiền tố `feat:`, `fix:`, `tune:`, `docs:`.
- **Cấu trúc tối giản, thủ công, dễ bóc tách:** Luôn viết code tường minh, dễ đọc, dễ sửa từng phần (giống cách kỹ sư viết thủ công); không gộp nhiều logic không liên quan vào một hàm/file một cách mất kiểm soát — chỉ gom lại khi thật sự hợp lý.


