# Đường biên tiếp giáp mặt nước trích xuất từ U-Net WATER_MASK
# (phần tử của EnvironmentState.shorelines[]). Dùng chung cho BỜ và VẬT CẢN:
# bên Camera AI không nhận diện lớp vật cản nên đánh chuỗi điểm "không được chạm"
# dọc đường tiếp xúc giữa vật cản và mặt nước (waterline contour).

# Loại đường biên (mặc định 0 để tương thích ngược)
uint8 CONTOUR_SHORE=0      # bờ / kè: cố định, nhớ lâu
uint8 CONTOUR_OBSTACLE=1   # vật cản nổi: nhớ ngắn, sinh "bóng che" phía sau
uint8 contour_type

# 10–25 điểm (x, y, z = 0) tính bằng MÉT trong khung EnvironmentState.frame_id (chuẩn FLU)
geometry_msgs/Point32[] boundary_points_m

# true nếu chuỗi điểm là đa giác khép kín (vật cản thấy trọn chu vi mép nước);
# false nếu chỉ thấy mép nước phía trước camera (thường gặp)
bool closed

# false khi mặt nạ nước không đáng tin (lóa nắng, servo đang quay, ...)
bool mask_valid
