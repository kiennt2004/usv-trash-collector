# Hướng Dẫn Kết Nối MAVLink & MAVROS Cho Tàu Thu Gom Rác USV (Pixhawk 6C + ROS 2 Jazzy)

Tài liệu hướng dẫn thực hành cấu hình **Pixhawk 6C (ArduPilot ArduRover `GUIDED`)** giao tiếp với **ROS 2 Jazzy** trên cả **Laptop WSL2 Ubuntu 24.04** (bench test qua `usbipd-win`) và **Raspberry Pi 5 Ubuntu Server 24.04** (vận hành thực tế qua UART `TELEM2` tốc độ `921600` baud) cho tàu thu gom rác vi sai 2 động cơ đẩy (`0.55 m × 0.32 m × 0.20 m`, khối lượng `2.65 kg`).

---

## 1. Kiến Trúc Bộ Não Kép (Dual-Brain Architecture)

Hệ thống tuân thủ nghiêm ngặt quy tắc phân tầng trong `.agents/rules/usv-ros2.md`:

| Phân tầng | Phần cứng / Phần mềm | Nhiệm vụ chính | Giao tiếp MAVROS / ROS 2 |
| :--- | :--- | :--- | :--- |
| **Tầng Cao** | **Raspberry Pi 5 / WSL2** (`ROS 2 Jazzy` + `Nav2` + `mission_manager`) | Quy hoạch phủ `C* Coverage`, tối ưu tuần tra `IACO` 2 tầng, quét xác nhận `360°`, điều khiển bám quỹ đạo `MPPIController` (`DiffDrive`) | Xuất `/cmd_vel` (`geometry_msgs/msg/Twist`, `enable_stamped_cmd_vel: false`) $\rightarrow$ `pixhawk_mavlink_bridge` (kẹp biên `vx ∈ [-0.35, 0.80] m/s`, `wz ∈ [-1.0, 1.0] rad/s`, watchdog `0.5 s`, stream `20 Hz`) $\rightarrow$ `/mavros/setpoint_velocity/cmd_vel_unstamped` |
| **Tầng Thấp** | **Pixhawk 6C** (`ArduPilot ArduRover v4.5+`, chế độ `GUIDED`) | **Tầng 1:** Hợp nhất cảm biến `NavEKF3` (IMU + GPS + Compass)<br>**Tầng 5:** Trộn kênh vi sai Skid-Steer ra PWM ESC & Failsafe phần cứng | Phát `/mavros/local_position/odom` & `/mavros/imu/data` (`50 Hz`, hệ trục **REP-103 FLU**: `+X` mũi tàu, `+Y` mạn trái, `+Z` hướng lên, `+Yaw` quay trái/CCW) $\rightarrow$ relay sang `/odom`, `/usv/imu/data` và TF `odom -> base_link` |

> **Lưu ý quan trọng:** Trên tàu thực tế, **KHÔNG** chạy `robot_localization` (EKF trên ROS 2) và **KHÔNG** chạy `thruster_mixer` (node trộn lực đẩy chỉ dành cho Gazebo). Toàn bộ định vị EKF3 và trộn PWM động cơ trái/phải do Pixhawk 6C đảm nhiệm.

---

## 2. Checklist Tham Số ArduRover Chuẩn Trên Pixhawk 6C

Kết nối Pixhawk 6C với **Mission Planner** hoặc **QGroundControl**, nạp firmware **ArduRover (Boat)** mới nhất và thiết lập bảng tham số sau trong mục *Full Parameter List*:

### 2.1. Khung tàu mặt nước & Động cơ đẩy vi sai (Differential / Skid-Steer Boat)

| Tham số | Giá trị chuẩn | Ý nghĩa kỹ thuật |
| :--- | :---: | :--- |
| `FRAME_CLASS` | `2` | `Boat` — Khai báo phương tiện mặt nước (`MAV_TYPE_SURFACE_BOAT`) cho thuật toán `NavEKF3`. |
| `FRAME_TYPE` | `0` | Khung tàu tiêu chuẩn; ArduRover tự động kích hoạt trộn vi sai **Skid-Steering** khi gán cặp ngõ ra `73` & `74`. |
| `PILOT_STEER_TYPE` | `1` | `Two Paddles` / điều khiển vi sai chuẩn cho tàu 2 động cơ đẩy (đồng bộ chiều đánh lái khi lùi tàu). |
| `SERVO1_FUNCTION` | `73` | `ThrottleLeft` — Động cơ đẩy **Mạn Trái** (cắm tại cổng **I/O PWM OUT 1** của Pixhawk 6C). |
| `SERVO3_FUNCTION` | `74` | `ThrottleRight` — Động cơ đẩy **Mạn Phải** (cắm tại cổng **I/O PWM OUT 3** của Pixhawk 6C). |
| `SERVO1_MIN` / `TRIM` / `MAX` | `1100` / `1500` / `1900` | Dải xung PWM (µs) cho ESC hai chiều (tiến/dừng/lùi); `1500 µs` là điểm dừng `0`. |
| `SERVO3_MIN` / `TRIM` / `MAX` | `1100` / `1500` / `1900` | Tương tự cho ESC mạn phải. Dùng `SERVO1_REVERSED` / `SERVO3_REVERSED` (`0` hoặc `1`) nếu động cơ quay ngược chiều tiến `+X`. |
| `CRUISE_SPEED` / `WP_SPEED` | `0.80` | Tốc độ hành trình chuẩn `0.80 m/s` khớp với cấu hình `vx_max` của `MPPIController` cho thân tàu `0.55 × 0.32 m`. |
| `MOT_SLEWRATE` | `75` | Giới hạn tốc độ tăng ga (`75 %/s`) chống sụt áp đột ngột trên đường nguồn ESC 24V. |

> **Chú ý cổng PWM trên Pixhawk 6C:** Pixhawk 6C tách riêng đầu cắm **I/O PWM OUT** (`MAIN 1..8` $\leftrightarrow$ `SERVO1..SERVO8`) và **FMU PWM OUT** (`AUX 1..6` $\leftrightarrow$ `SERVO9..SERVO14`). Cắm dây tín hiệu 2 ESC vào cổng **I/O PWM OUT 1** (`SERVO1`) và **I/O PWM OUT 3** (`SERVO3`), đồng thời kiểm tra cấp nguồn rail PWM (nếu dùng ESC OPTO không có BEC, vẫn hoạt động bình thường vì dây tín hiệu PWM được cấp mức logic từ mạch I/O).

### 2.2. Truyền thông MAVLink2 tốc độ cao trên cổng `TELEM2` (`SERIAL2`)

| Tham số | Giá trị chuẩn | Ý nghĩa kỹ thuật |
| :--- | :---: | :--- |
| `SERIAL2_PROTOCOL` | `2` | `MAVLink2` trên cổng phần cứng **TELEM2** nối sang Raspberry Pi 5. |
| `SERIAL2_BAUD` | `921` | Tốc độ `921600 bps` — đảm bảo băng thông truyền Odom/IMU `50 Hz` và nhận lệnh vận tốc `20 Hz` độ trễ thấp. |
| `BRD_SER2_RTSCTS` | `0` | Tắt Hardware Flow Control (`RTS/CTS`) khi chỉ đấu 3 dây `TX - RX - GND` sang GPIO UART của Pi 5. |
| `SR2_POSITION` | `50` | Tốc độ gửi vị trí/vận tốc `LOCAL_POSITION_NED` (`50 Hz`) về MAVROS. |
| `SR2_EXTRA1` | `50` | Tốc độ gửi góc tư thế & IMU `ATTITUDE` (`50 Hz`) về MAVROS. |
| `SR2_EXT_STAT` | `10` | Tốc độ gửi trạng thái hệ thống, GPS, Pin (`10 Hz`). |

*(Lưu ý: Khi test bàn qua cổng USB-C của Pixhawk 6C, ArduRover dùng `SERIAL0_PROTOCOL = 2` mặc định và tự nhận tốc độ USB CDC trên `/dev/ttyACM0`).*

### 2.3. Kiểm tra An toàn & Failsafe (`ARMING_CHECK`, `FS_*`)

| Tham số | Giá trị chuẩn | Ý nghĩa kỹ thuật |
| :--- | :---: | :--- |
| `ARMING_CHECK` | `1` | **Bắt buộc đặt `= 1` (Enable All)** khi hạ thủy thực tế (kiểm tra đủ GPS 3D Fix, Compass, IMU, RC, Pin). *Chỉ tạm tắt một số cờ khi bench test trong nhà không có sóng GPS và **đã tháo chân vịt**.* |
| `FS_GCS_ENABLE` | `1` (hoặc `2`) | Kích hoạt Failsafe mất kết nối MAVLink từ GCS / Companion Computer (`1`/`2`: tự chuyển sang `HOLD` dừng động cơ sau `FS_TIMEOUT`). |
| `FS_THR_ENABLE` | `1` (hoặc `2`) | Failsafe mất sóng tay điều khiển RC bảo hiểm $\rightarrow$ chuyển ngay về `HOLD`. |
| `FS_CRASH_CHECK` | `1` (hoặc `2`) | Phát hiện va chạm / mắc cạn (`1`: `Hold`, `2`: `Hold and Disarm`) giúp bảo vệ không cháy ESC và động cơ khi kẹt rác hoặc kè bờ. |
| `FS_EKF_ACTION` | `1` | Chuyển tàu sang `HOLD` nếu bộ lọc `NavEKF3` mất hội tụ la bàn/GPS. |

### 2.4. Bố trí La bàn (Compass) & Chống nhiễu Điện từ Nguồn 24V

- **Khoảng cách tối thiểu `20–30 cm`:** Đặt cụm **GPS + External Compass** trên trụ nâng (mast) cách tối thiểu **`20–30 cm`** khỏi dây nguồn động lực **24V**, cặp **ESC**, và 2 động cơ BLDC dưới đáy tàu `0.55 × 0.32 × 0.20 m`.
- **Xoắn đôi dây nguồn (Twisted Pair):** Dây cấp nguồn `+24V` và `GND` từ pin đến bộ chia nguồn/ESC phải được xoắn đôi sát nhau để triệt tiêu từ trường dòng một chiều cường độ lớn khi tàu tăng tốc.
- **Hiệu chuẩn ngoài trời:** Sau khi đi dây cố định hoàn chỉnh trên tàu, thực hiện **Accelerometer Calibration**, **Large Vehicle MagCal / Onboard Compass Calibration**, và **CompassMot** ngoài bãi thoáng (cách xa bàn sắt, bê tông cốt thép).

---

## 3. Kết Nối Phần Cứng Từng Bước (WSL2 & Raspberry Pi 5)

### 3.1. Bench Testing trên Laptop Windows + WSL2 (Ubuntu 24.04) qua `usbipd-win`

> **An toàn trước tiên:** **THÁO RỜI CHÂN VỊT** (hoặc ngắt nguồn động lực 24V ra ESC) trong suốt quá trình test bàn trên WSL2.

1. Cắm cáp USB-C từ Pixhawk 6C vào cổng USB trên máy tính Windows.
2. Mở **Windows PowerShell (Run as Administrator)** và chạy:
   ```powershell
   # 1. Liệt kê danh sách thiết bị USB để tìm BUSID của Pixhawk 6C (ví dụ: 2-3)
   usbipd list

   # 2. Chia sẻ cổng USB cho WSL2 (chỉ cần chạy 1 lần đầu cho BUSID đó)
   usbipd bind --busid <BUSID>

   # 3. Gắn Pixhawk 6C sang WSL2 (--auto-attach giúp tự gắn lại khi Pixhawk reboot)
   usbipd attach --wsl --auto-attach --busid <BUSID>
   ```
3. Mở terminal **WSL2 Ubuntu 24.04**, kiểm tra cổng `/dev/ttyACM0` đã xuất hiện:
   ```bash
   ls -l /dev/ttyACM0
   ```

### 3.2. Đấu nối Thực tế trên Raspberry Pi 5 (Ubuntu Server 24.04) qua UART `TELEM2`

#### a) Sơ đồ đấu dây `Pixhawk 6C TELEM2 (JST-GH 6-pin)` $\leftrightarrow$ `Raspberry Pi 5 GPIO`

Cả cổng `TELEM2` trên Pixhawk 6C và chân GPIO UART của Raspberry Pi 5 đều dùng mức logic **3.3V TTL** (đấu chéo `TX <-> RX`, chung `GND`):

| Chân Pixhawk 6C `TELEM2` (JST-GH 6P) | Tín hiệu | Đấu sang Raspberry Pi 5 (40-pin Header) | Ghi chú an toàn |
| :---: | :---: | :--- | :--- |
| **Pin 1** (Đỏ) | `+5V VCC` | **KHÔNG KẾT NỐI (NC)** | **Tuyệt đối không** cấp chéo nguồn 5V từ `TELEM2` vào rail của Pi 5; cấp nguồn Pi 5 riêng qua mạch Buck 24V $\rightarrow$ 5V/5A USB-C PD. |
| **Pin 2** | `TELEM2_TX` (3.3V) | **Pin 10** (`GPIO15 / UART0_RXD`) | Truyền dữ liệu Pixhawk $\rightarrow$ Pi 5. |
| **Pin 3** | `TELEM2_RX` (3.3V) | **Pin 8** (`GPIO14 / UART0_TXD`) | Truyền dữ liệu Pi 5 $\rightarrow$ Pixhawk. |
| **Pin 4** | `TELEM2_CTS` | Không kết nối (`BRD_SER2_RTSCTS = 0`) | Có thể nối nếu dùng cáp đủ 6 sợi và bật RTS/CTS. |
| **Pin 5** | `TELEM2_RTS` | Không kết nối (`BRD_SER2_RTSCTS = 0`) | Có thể nối nếu dùng cáp đủ 6 sợi và bật RTS/CTS. |
| **Pin 6** (Đen) | `GND` | **Pin 6** (hoặc Pin 9 / 14 `GND`) | **Bắt buộc** nối chung mass tín hiệu. |

#### b) Bật cổng `/dev/ttyAMA0` trên Raspberry Pi 5 (Ubuntu Server 24.04)

1. Mở file cấu hình firmware `/boot/firmware/config.txt`:
   ```bash
   sudo nano /boot/firmware/config.txt
   ```
   Đảm bảo có 2 dòng sau ở cuối mục `[all]`:
   ```ini
   enable_uart=1
   dtparam=uart0=on
   ```
2. Tắt serial login console trên cổng UART để tránh Linux chèn ký tự text làm hỏng khung truyền nhị phân MAVLink2:
   - Kiểm tra `/boot/firmware/cmdline.txt` và **xóa** cụm `console=serial0,115200` hoặc `console=ttyAMA0,115200` (giữ nguyên `console=tty1`).
   - Vô hiệu hóa dịch vụ getty trên `ttyAMA0`:
     ```bash
     sudo systemctl disable --now serial-getty@ttyAMA0.service
     ```
3. Khởi động lại Raspberry Pi 5 (`sudo reboot`) và xác nhận thiết bị `/dev/ttyAMA0` sẵn sàng:
   ```bash
   ls -l /dev/ttyAMA0
   ```
*(Tùy chọn dự phòng: Nếu dùng module chuyển đổi USB-to-TTL như FT232RL / CP2102 cắm vào cổng USB của Pi 5, thiết bị sẽ nhận diện tại `/dev/ttyUSB0:921600`).*

---

## 4. Cài Đặt Môi Trường & Chẩn Đoán Bằng `setup_mavlink_pixhawk.sh`

Workspace cung cấp sẵn công cụ tự động kiểm tra, cài đặt gói và bắt tay thử MAVLink tại `scripts/setup_mavlink_pixhawk.sh`:

### Bước 1 — Kiểm tra chẩn đoán môi trường (không cần quyền `root`)
```bash
cd ~/ros2_ws
./scripts/setup_mavlink_pixhawk.sh --check
```
Script kiểm tra đầy đủ: ROS 2 Jazzy, `ros-jazzy-mavros`, `ros-jazzy-mavros-extras`, `ros-jazzy-mavros-msgs`, `pymavlink`, bộ dữ liệu địa lý `/usr/share/GeographicLib` (`geoids/egm96-5.pgm`, `gravity`, `magnetic`), quyền nhóm `dialout`, và sự hiện diện của `/dev/ttyACM0`, `/dev/ttyAMA0`, `/dev/ttyUSB0`.

### Bước 2 — Cài đặt tự động các gói còn thiếu (Idempotent Install)
```bash
cd ~/ros2_ws
./scripts/setup_mavlink_pixhawk.sh --install

# Nạp lại quyền nhóm dialout ngay trong phiên terminal hiện tại (hoặc đăng xuất/đăng nhập lại):
newgrp dialout
```

### Bước 3 — Bắt tay kiểm tra `HEARTBEAT` trực tiếp với Pixhawk 6C
Trước khi chạy toàn bộ stack ROS 2, xác nhận đường truyền vật lý thông suốt bằng chế độ `--probe`:
```bash
# Trên WSL2 (qua cáp USB-C + usbipd-win):
./scripts/setup_mavlink_pixhawk.sh --probe /dev/ttyACM0 --baud 921600

# Trên Raspberry Pi 5 (qua cổng UART TELEM2):
./scripts/setup_mavlink_pixhawk.sh --probe /dev/ttyAMA0 --baud 921600
```
Khi thành công, script sẽ in ra `[  OK  ] HEARTBEAT received! sys_id=1, comp_id=1, protocol=v2.0, autopilot=ArduPilot, type=Surface Boat (FRAME_CLASS=2), mode=MANUAL/HOLD, armed=DISARMED`.

---

## 5. Build & Khởi Chạy Hệ Thống ROS 2 Trên Tàu Thực Tế

### 5.1. Biên dịch Workspace
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select usv_interfaces usv_gazebo_sim usv_navigation
source ~/ros2_ws/install/setup.bash
```

### 5.2. Khởi chạy `usv_pixhawk_real.launch.py`

1. **Bench Test trên WSL2 (`/dev/ttyACM0:921600`, chưa bật tự hành ngay để kiểm tra cảm biến an toàn):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch usv_navigation usv_pixhawk_real.launch.py \
     fcu_url:=/dev/ttyACM0:921600 \
     enable_nav2:=false \
     enable_mission:=false
   ```

2. **Vận hành đầy đủ trên Raspberry Pi 5 (`TELEM2` `/dev/ttyAMA0:921600` + Nav2 + `mission_manager`):**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash
   ros2 launch usv_navigation usv_pixhawk_real.launch.py \
     fcu_url:=/dev/ttyAMA0:921600 \
     use_sim_time:=false \
     enable_nav2:=true \
     enable_mission:=true \
     auto_guided:=false
   ```
   *(Nếu muốn vừa chạy ROS 2 trên Pi 5 vừa chuyển tiếp MAVLink qua Wi-Fi về máy tính chạy QGroundControl/Mission Planner tại IP `192.168.1.100`, thêm đối số `gcs_url:=udp://@192.168.1.100:14550`).*

   Các tham số launch chính của `usv_pixhawk_real.launch.py`:
   - `fcu_url`: Đường dẫn cổng nối tiếp Pixhawk 6C (mặc định `"/dev/ttyACM0:921600"`, trên Pi 5 đặt `"/dev/ttyAMA0:921600"` hoặc `"/dev/ttyUSB0:921600"`).
   - `gcs_url`: Chuyển tiếp UDP MAVLink về trạm mặt đất GCS (mặc định `""`).
   - `use_sim_time`: Đồng hồ thời gian thực (mặc định `"false"`).
   - `enable_nav2`: Khởi chạy stack điều hướng Nav2 `MPPIController` + `SmacPlannerHybrid` (mặc định `"true"`).
   - `enable_mission`: Khởi chạy máy trạng thái `mission_manager` `C*` + `IACO` + `360° Scan` (mặc định `"true"`).
   - `auto_guided`: Tự động chuyển sang `GUIDED` khi kết nối (mặc định `"false"` để đảm bảo an toàn).

### 5.3. Quy trình Kiểm tra & Kích hoạt Chế độ `GUIDED` An toàn

Mở một terminal thứ hai (đã `source ~/ros2_ws/install/setup.bash`) để giám sát và điều khiển trạng thái Pixhawk 6C:

```bash
# 1. Kiểm tra kết nối MAVROS & trạng thái cầu nối (connected: true, tần số Odom/IMU ~50 Hz)
ros2 topic echo /mavros/state --once
ros2 topic echo /usv/pixhawk/bridge_status --once
ros2 topic hz /odom /usv/imu/data

# 2. Chuyển Pixhawk 6C sang chế độ GUIDED
ros2 service call /usv/pixhawk/set_guided std_srvs/srv/Trigger "{}"

# 3. Arm động cơ khi tàu đã ở dưới nước an toàn (hoặc đã tháo chân vịt khi test bàn)
ros2 service call /usv/pixhawk/arm std_srvs/srv/Trigger "{}"

# 4. DỪNG KHẨN CẤP (chuyển ngay về HOLD & khóa vận tốc = 0 m/s) hoặc DISARM
ros2 service call /usv/pixhawk/hold_stop std_srvs/srv/Trigger "{}"
ros2 service call /usv/pixhawk/disarm std_srvs/srv/Trigger "{}"
```

---

## 6. Bảng Xử Lý Sự Cố Thường Gặp (Troubleshooting)

| Triệu chứng | Nguyên nhân phổ biến | Cách khắc phục nhanh |
| :--- | :--- | :--- |
| `mavros_node` tự tắt ngay khi bật với lỗi `GeographicLib: File not readable .../egm96-5.pgm` | Chưa cài bộ dữ liệu địa lý `GeographicLib` (`geoids/egm96-5.pgm`). | Chạy `./scripts/setup_mavlink_pixhawk.sh --install` (tự chạy `install_geographiclib_datasets.sh`). |
| `Permission denied: '/dev/ttyACM0'` hoặc `'/dev/ttyAMA0'` | Tài khoản hiện tại chưa thuộc nhóm `dialout` hoặc chưa nạp lại phiên shell. | Chạy `./scripts/setup_mavlink_pixhawk.sh --install`, sau đó gõ `newgrp dialout` hoặc đăng xuất/đăng nhập lại. |
| `connected: False` trên `/mavros/state` qua cổng `TELEM2` Pi 5 | Đấu thẳng `TX-TX` thay vì đấu chéo `TX-RX`, sai tốc độ baud, hoặc `serial-getty` chiếm cổng. | Đấu chéo `Pin 2 (TX) -> GPIO15 (RX)`, `Pin 3 (RX) -> GPIO14 (TX)`, đặt `SERIAL2_PROTOCOL=2`, `SERIAL2_BAUD=921`, tắt `serial-getty@ttyAMA0`. |
| Tàu không quay chân vịt dù đã ở `GUIDED` + `ARMED` và có `/cmd_vel` | Sai cổng cắm ESC (`FMU PWM` thay vì `I/O PWM`), chưa gán `73`/`74`, hoặc watchdog ngắt. | Cắm ESC vào **I/O PWM OUT 1 & 3**, đặt `SERVO1_FUNCTION=73`, `SERVO3_FUNCTION=74`, kiểm tra `ros2 topic echo /mavros/setpoint_velocity/cmd_vel_unstamped`. |
| Góc mũi tàu Yaw trên `/odom` trôi hoặc báo `EKF3 Yaw Inconsistency` khi tăng ga | Nhiễu từ trường dòng 24V từ dây nguồn ESC lên la bàn. | Nâng cao module GPS+Compass cách dây 24V/ESC **`20–30 cm`**, xoắn đôi dây nguồn và chạy lại hiệu chuẩn la bàn ngoài trời. |
