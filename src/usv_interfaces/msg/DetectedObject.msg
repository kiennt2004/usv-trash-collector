# Một vật thể phát hiện bởi YOLOv8s + Tracking (phần tử của EnvironmentState.objects[])
# Tọa độ x_m, y_m tính bằng MÉT trong khung EnvironmentState.frame_id (chuẩn FLU).

uint8 CLASS_TRASH=0
uint8 CLASS_OBSTACLE=1
uint8 CLASS_PERSON=2

# Nhãn đối tượng: 0 = TRASH, 1 = OBSTACLE, 2 = PERSON
uint8 class_id

# ID bám vết ByteTrack/BoT-SORT (>= 0), -1 nếu chưa gán được
int32 track_id

# Độ tự tin YOLO, miền [0.0, 1.0]
float32 confidence

# Điểm tiếp xúc mặt nước của vật (mét): x_m > 0 phía trước, y_m > 0 lệch TRÁI, y_m < 0 lệch PHẢI
float32 x_m
float32 y_m

# Bề rộng ngang thực tế của vật trên mặt nước (mét)
float32 width_plane_m

# range_valid = false khi (x_m, y_m) không đáng tin: PAN_MOVING, BBOX_CLIP, ABOVE_HORIZON, OUT_OF_WATER
bool range_valid
# size_valid = false khi width_plane_m không đáng tin (hộp bao bị cắt mép ảnh, ...)
bool size_valid
string invalid_reason

# Sai số lệch tâm ngang chuẩn hóa trên ảnh, miền [-1.0, +1.0]
# norm_x_error = ((W/2) - u_c) / (W/2); > 0: vật lệch TRÁI ảnh, < 0: lệch PHẢI ảnh
float32 norm_x_error
