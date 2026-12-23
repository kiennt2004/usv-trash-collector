# Topic: /usv/camera_mount_state (50 Hz) — Khối Điều khiển (Kiên) -> Khối Camera AI (Khang)
# Quy ước trục ROS REP-103 FLU.

# stamp: thời điểm đo góc (để AI nội suy đúng góc tại capture_stamp của ảnh)
std_msgs/Header header

# Góc nghiêng thân tàu từ IMU (STM32F407 + GY-85 / Gazebo), đơn vị radian
float32 roll_rad
float32 pitch_rad

# Góc thực tế cổ Servo Arducam B0283 / GH-S37D (556..2444 µs), radian, miền [-1.484, +1.484] (±85°).
# (Tương thích ngược với cổ ST3215 ±135° trong mô phỏng.)
# > 0: camera quay sang TRÁI, < 0: camera quay sang PHẢI
float32 pan_angle_rad

# true khi servo đang quay nhanh (|omega_pan| > 0.15 rad/s) -> AI phải gán range_valid = false
bool is_pan_moving
