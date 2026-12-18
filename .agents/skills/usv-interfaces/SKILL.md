---
name: usv-interfaces
description: Hợp đồng dữ liệu chuẩn 2 chiều giữa Khối Điều khiển (ROS 2) và Khối Camera AI (YOLOv8s + U-Net) qua package usv_interfaces.
---

# Hợp đồng Dữ liệu `usv_interfaces` (`ament_cmake`)

Sử dụng khi tạo, chỉnh sửa hoặc tích hợp các topic giao tiếp giữa Khối Điều khiển (Kiên) và Khối AI (Khang).

## Quy ước chung
- Hệ trục **ROS FLU**: `x_m > 0` tiến trước camera, `y_m > 0` lệch TRÁI, `y_m < 0` lệch PHẢI.
- Góc xoay servo `pan_angle_rad`: dương (`> 0`) quay TRÁI, âm (`< 0`) quay PHẢI.

## 4 Message chuẩn cần có trong `usv_interfaces/msg/`

1. **`MountPoseState.msg`** (Topic `/usv/camera_mount_state` @ 50Hz — Điều khiển → AI)
   - `std_msgs/Header header`
   - `float32 roll_rad`
   - `float32 pitch_rad`
   - `float32 pan_angle_rad`
   - `bool is_pan_moving` (`true` khi servo đang quay nhanh để AI gán `range_valid = false`)

2. **`DetectedObject.msg`**
   - `uint8 class_id` (`0`: `CLASS_TRASH`, `1`: `CLASS_OBSTACLE`, `2`: `CLASS_PERSON`)
   - `int32 track_id`
   - `float32 confidence`
   - `float32 x_m`
   - `float32 y_m`
   - `float32 width_plane_m` (bề rộng phẳng vật cản tính bằng mét)
   - `bool range_valid`
   - `bool size_valid`
   - `string invalid_reason`
   - `float32 norm_x_error` (trong `[-1.0, +1.0]` phục vụ Visual Servoing)

3. **`ShorelineContour.msg`**
   - `uint8 contour_type` (`CONTOUR_SHORE=0` bờ/kè, `CONTOUR_OBSTACLE=1` vật cản nổi; mặc định 0). Camera AI KHÔNG nhận diện lớp vật cản: vật cản được báo bằng chuỗi điểm tiếp xúc vật–nước (`CONTOUR_OBSTACLE`), điều khiển tự sinh "bóng che" phía sau.
   - `geometry_msgs/Point32[] boundary_points_m` (10–25 điểm mét dọc đường tiếp giáp mặt nước từ U-Net `WATER_MASK`)
   - `bool closed` (đa giác khép kín hay chỉ mép nước phía trước)
   - `bool mask_valid`

4. **`EnvironmentState.msg`** (Topic `/usv/env_state` @ ≥ 10Hz — AI → Điều khiển)
   - `std_msgs/Header header` (`stamp = capture_stamp` lúc chụp ảnh)
   - `string frame_id`
   - `uint8 system_status` (`0`: `READY`, `1`: `RUNNING`, `2`: `DEGRADED`, `3`: `FAULT`)
   - `bool person_alert`
   - `DetectedObject[] objects`
   - `ShorelineContour[] shorelines`
