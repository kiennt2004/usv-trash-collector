# Topic: /usv/env_state (>= 10 Hz) — Khối Camera AI (Khang) -> Khối Điều khiển (Kiên)

uint8 STATUS_READY=0
uint8 STATUS_RUNNING=1
uint8 STATUS_DEGRADED=2
uint8 STATUS_FAULT=3

# header.stamp = capture_stamp (thời điểm chụp ảnh, KHÔNG phải lúc AI chạy xong)
std_msgs/Header header

# Khung tọa độ của mọi x_m, y_m, boundary_points_m trong bản tin này:
# "camera_link" (khuyên dùng), "base_link", "odom" hoặc "map"
string frame_id

# Trạng thái pipeline AI: 0 READY, 1 RUNNING, 2 DEGRADED, 3 FAULT
uint8 system_status

# true khi có người trong vùng nguy hiểm -> dừng khẩn cấp
bool person_alert

DetectedObject[] objects
ShorelineContour[] shorelines
