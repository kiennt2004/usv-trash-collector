# Topic: /usv/camera_mount_state (50 Hz) — Khối Điều khiển (Kiên) -> Khối Camera AI (Khang)
# Quy ước trục ROS REP-103 FLU.

# stamp: thời điểm đo góc (để AI nội suy đúng góc tại capture_stamp của ảnh)
std_msgs/Header header

# Góc nghiêng thân tàu từ IMU (Pixhawk 6C / Gazebo), đơn vị radian
float32 roll_rad
float32 pitch_rad

# Góc thực tế cổ Servo ST3215, radian, miền [-2.356, +2.356] (±135°)
# > 0: camera quay sang TRÁI, < 0: camera quay sang PHẢI
float32 pan_angle_rad

# true khi servo đang quay nhanh (|omega_pan| > 0.15 rad/s) -> AI phải gán range_valid = false
bool is_pan_moving
