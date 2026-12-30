---
name: usv
description: Hiển thị menu lệnh tóm tắt để vận hành tự hành USV (thuyền thật Pi 5 + STM32 và mô phỏng Gazebo) khi người dùng gõ /usv hoặc hỏi menu lệnh nhanh.
---

# Menu Lệnh Nhanh USV (`/usv`)

Khi người dùng gọi `/usv` (hoặc yêu cầu xem menu lệnh chọn nhanh):
1. Hiển thị ngay bảng danh sách lệnh tóm tắt ngắn gọn bên dưới (không tự chạy bất kỳ lệnh phần cứng/mô phỏng nào trước khi người dùng chọn).
2. Hỏi người dùng muốn **chọn số nào** để chạy (hoặc cung cấp ngay câu lệnh copy-paste tương ứng).

## Bảng lệnh tóm tắt (`~/ros2_ws/scripts/run_usv_auto.sh`)

### Thuyền thật (Raspberry Pi 5 + STM32F407)
| Số | Lệnh ngắn | Tóm tắt |
| :---: | :--- | :--- |
| **1** | `usv real --tmux` | Chạy nền 3 khung (Nav2 + AI + HUD + CLI), rớt SSH thuyền vẫn tự hành |
| **2** | `usv real --wifi-watchdog <IP>` | Mất ping laptop `>= 3s` tự trả Relay K1 về tay cầm FlySky RC |
| **3** | `usv real --dry-run` | Test khô trên cạn không mở UART `/dev/ttyAMA0` |

### Quyền lái & An toàn
| Số | Lệnh ngắn | Tóm tắt |
| :---: | :--- | :--- |
| **4** | `usv start` | Xóa chốt E-Stop, đóng K1 -> Auto, ARM và bật tự hành |
| **5** | `usv rc` | Trả lái tay RC (vẫn giữ Camera AI, EKF & Rosbag đang chạy) |
| **6** | `usv estop` | Phanh khẩn cấp `< 20 ms`, chốt khóa cứng BTS7960 & nhả K1 về RC |
| **7** | `usv stop` | Dừng tự hành, DISARM & nhả K1 về RC |

### Giám sát & Trạm mặt đất
| Số | Lệnh ngắn | Tóm tắt |
| :---: | :--- | :--- |
| **8** | `usv status --watch` | Bảng HUD trực tiếp trên SSH (không cần GUI); thêm `--sim` để xem Gazebo |
| **9** | `usv rviz` | Mở RViz2 trên Laptop (WSL2) xem trực tiếp thuyền thật qua Wi-Fi |
| **10** | `usv attach` | Vào lại phiên `tmux` sau khi rớt SSH |

### Mô phỏng Gazebo & Thực nghiệm ĐATN
| Số | Lệnh ngắn | Tóm tắt |
| :---: | :--- | :--- |
| **11** | `usv sim` | Mở Gazebo + RViz2 (`ilos_mrpp`, cô lập `DOMAIN=10 LOCALHOST`) |
| **12** | `usv sim headless --rtf 2.0 --bag-full <tên>` | Chạy nhanh không GUI + ghi ros2 bag 3D đầy đủ |
| **13** | `usv sim headless --ablation <mppi\|ilos\|ilos_vs>` | Chạy đối chứng chuẩn lấy số liệu báo cáo ĐATN |

### Vùng nhiệm vụ & Tiện ích
| Số | Lệnh ngắn | Tóm tắt |
| :---: | :--- | :--- |
| **14** | `usv clean` | Dọn sạch mọi tiến trình Gazebo / ROS 2 / tmux treo |
| **15** | `usv data [status\|migrate\|backup]` | Xem dung lượng SD & quản lý `~/usv_data/{trips,bags,heatmap}` |
| **16** | `usv help` | Xem toàn bộ cờ (`--bounds`, `--gps-box`, `--sweep`, `--cell-size`, `--phase2`, `--heatmap`, `--fresh-heatmap`, `--ai-source`, `--no-map`, `--no-trip-log`) |
| **17** | `usv` (không tham số) | Mở menu tương tác gõ số trực tiếp trong terminal |
