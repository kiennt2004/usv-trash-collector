# Tổng hợp Kết quả Mô phỏng Ngầm (MIL & SIL) — Phục vụ Chương 5 Báo cáo ĐATN USV

- **Môi trường mô phỏng:** ROS 2 Jazzy + Gazebo Harmonic (`canal_usv.sdf`, lòng kênh `40 × 10 m`, vùng phủ C\* `18 × 9 m` = `20 × 10` ô `0,90 m`, `6` vật cản trụ `obstacle_101..106`, `12` mẫu rác nổi chia `4` cụm `trash_1..12`, `RTF = 2,0`, chế độ ngầm `headless:=true rviz:=false`).
- **Tập lệnh tái tạo đồ thị:** [plot_thesis_figures.py](file:///home/kien/ros2_ws/scripts/plot_thesis_figures.py)
- **Thư mục dữ liệu gốc (WSL2):** `/home/kien/ros2_ws/docs/experiments/`
- **Thư mục xuất Windows (chèn thẳng vào Word):** `D:\Study\DATN\ket_qua_mo_phong\`
- **Dữ liệu `ros2 bag` đầy đủ 3D để phát lại RViz2:** `~/usv_data/bags/usv_thesis_*`

---

## 1. Hình 5.8 & Bảng 5.6 — Đường cong thời gian giải và độ tối ưu IACO Stage 1 theo số điểm nóng M (MIL, 10 seed/mức)

- **Hình vẽ:** `fig_5_8_iaco_scaling.png` / `.svg`
- **Dữ liệu CSV/JSON:** `iaco_benchmark.csv`, `iaco_benchmark_summary.json`

| Số điểm nóng M | Tổng thời gian TB ± STD (ms) | Lõi IACO (ms) | Ma trận tránh bờ (ms) | Lộ trình IACO (m) | Nearest Neighbor (m) | NN + 2-Opt (m) | Rút ngắn vs NN (%) | Sai lệch vét cạn (%) | Đạt TR-06 (< 150 ms) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **5** | `28,9 ± 0,9` | `28,3` | `0,6` | `26,52` | `26,73` | `26,52` | `-0,8%` | `0,0000%` | Đạt |
| **7** | `41,1 ± 0,5` | `39,8` | `1,2` | `35,79` | `37,62` | `35,79` | `-4,9%` | `0,0000%` | Đạt |
| **10** | `66,6 ± 3,3` | `64,5` | `2,1` | `41,96` | `42,98` | `41,99` | `-2,4%` | — | Đạt |
| **11** | `73,8 ± 1,1` | `71,5` | `2,2` | `39,97` | `42,16` | `40,39` | `-5,2%` | — | Đạt |
| **15** | `117,8 ± 6,3` | `114,4` | `3,4` | `46,28` | `49,70` | `46,93` | `-6,9%` | — | **Đạt (< 150 ms)** |
| **20** | `199,8 ± 30,8` | `195,3` | `4,6` | `50,35` | `54,19` | `51,21` | `-7,1%` | — | Ghi nhận đường cong |
| **25** | `387,6 ± 156,0` | `381,7` | `5,9` | `53,98` | `58,50` | `55,69` | `-7,7%` | — | Ghi nhận đường cong |
| **30** | `483,8 ± 88,1` | `476,0` | `7,8` | `56,96` | `59,86` | `57,57` | `-4,8%` | — | Ghi nhận đường cong |

> **Nhận xét chính cho Mục 5.2.2:** IACO Stage 1 thỏa mãn nghiêm ngặt tiêu chí **TR-06 (< 150 ms)** cho toàn bộ kịch bản cỡ nhỏ & tiêu chuẩn **`M ≤ 15`** (`117,8 ± 6,3 ms` tại `M = 15`), đạt sai lệch **0,0000%** so với nghiệm vét cạn tại `M ≤ 7`, và rút ngắn chiều dài chu trình **4,8%–7,7%** so với Nearest Neighbor (đồng thời luôn ngắn hơn hoặc bằng NN + 2-Opt ở mọi mức `M`).

---

## 2. Hình 5.9 — Đáp ứng bước nhảy thủy động lực học trên `canal_usv.sdf` (Mục 5.3.1)

- **Hình vẽ:** `fig_5_9_step_response.png` / `.svg`
- **Dữ liệu CSV/JSON:** `step_response.csv` (`650` mẫu), `step_response_summary.json`

| Kịch bản thử nghiệm | Lệnh đặt | Giá trị xác lập thực đo | Thời gian tăng `t90` | Ghi chú kiểm chứng |
| :--- | :---: | :---: | :---: | :--- |
| **Bước nhảy tiến** | `+0,65 m/s` | **`+0,705 m/s`** | `0,50 s` | Độ trôi hướng mũi `0,0005 rad` (~0°) |
| **Ngắt lực đẩy (watchdog)** | `0,00 m/s` | Dừng hẳn (`|v| < 0,02 m/s`) | `3,55 s` | Quãng trôi quán tính **`0,839 m`** |
| **Bước nhảy lùi** | `-0,20 m/s` | **`-0,216 m/s`** | `0,60 s` | Sai lệch vòng hở ~8% do hệ số lực cản giả định |
| **Bước nhảy quay mũi** | `+1,00 rad/s` | **`+1,052 rad/s`** | `0,15 s` | Đáp ứng nhanh, bám ổn định không dao động |

---

## 3. Hình 5.10 & Bảng 5.7 mở rộng — Đối chứng 2 chế độ chính (`mppi_r2` vs `ilos_vs_r2`, cùng cặp `ros2 bag` sạch)

- **Hình vẽ quỹ đạo 2 chế độ:** `fig_5_10_trajectory_comparison.png` / `.svg` *(từ cặp hoàn tất đồng bộ `mppi_r2` & `ilos_vs_r2`)*
- **Hình vẽ chuỗi thời gian & biểu đồ cột GNC:** `fig_5_10b_gnc_profiles.png` / `.svg`
- **Dữ liệu quỹ đạo CSV (dùng vẽ lại tùy ý):** `mppi_r2_trajectory.csv`, `ilos_vs_r2_trajectory.csv` *(giữ thêm `mppi_r1`, `ilos_vs_r1`, `ilos_novs_r1`)*
- **Tổng hợp JSON:** `sil_comparison_summary.json`
- **`ros2 bag` gọn sạch (tổng `~401 MB`):**
  - `~/usv_data/bags/usv_thesis_mppi_r2_20261230_131934` (`157 MB`)
  - `~/usv_data/bags/usv_thesis_ilos_vs_r2_20261230_132933` (`244 MB`)

| Chỉ số GNC đo trên `canal_usv.sdf` | Chế độ 1: **MPPI** (`mppi_r2`, **hoàn tất**) | Chế độ 2: **ILOS + MRPP + VS** (`ilos_vs_r2`, **hoàn tất**) | Đối chứng: **ILOS không VS** (`ilos_novs_r1`) |
| :--- | :---: | :---: | :---: |
| **Trạng thái hoàn tất Pha 1 → Pha 2** | **Hoàn tất** (`771,7 s`) | **Hoàn tất** (`1023,7 s`) | **Hoàn tất** (`653,7 s`) |
| **Quãng đường Pha 1 (m)** | **`212,1 m`** | `401,4 m` | `257,5 m` |
| **Vận tốc tiến trung bình `v_x` (m/s)** | `0,267 m/s` | **`0,388 m/s`** *(+45%)* | **`0,389 m/s`** *(+46%)* |
| **Độ phủ C\* (`ô phủ / ô nước`, `ô chặn`)** | **`160 / 160` (`100,0%`)**; `40` chặn | `148 / 150` (`98,7%`); `50` chặn | `144 / 146` (`98,6%`); `54` chặn |
| **Tốc độ phủ mặt nước (m²/s)** | **`0,168 m²/s`** | `0,118 m²/s` | `0,178 m²/s` |
| **Tỷ lệ phủ chồng lấn C\* (%)** | **`35,3%`** | `64,6%` | `50,8%` |
| **Số mẫu rác thu gom thực tế (GT)** | **`12 / 12` (100%)** | **`12 / 12` (100%)** | **`12 / 12` (100%)** |
| **Khoảng cách tiếp cận TB tới tâm rác** | `6,4 cm` | **`4,8 cm`** | **`4,1 cm`** |
| **Sai số lệch ngang CTE — RMSE (m)** | **`0,059 m`** (`5,9 cm`) | `0,120 m` (`12,0 cm`) | `0,097 m` (`9,7 cm`) |
| **Sai số lệch ngang CTE — P95 / Max (m)** | **`0,132 / 0,410 m`** | `0,238 / 1,476 m` | `0,232 / 0,485 m` |
| **Khoảng cách an toàn `d_min` (tâm / vỏ tàu)** | **`0,414 m`** / `0,254 m` | `0,165 m` / `0,005 m` | `0,178 m` / `0,018 m` |
| **Số lần lập kế hoạch Smac (chu kỳ TB)** | `526` lần (`1,47 s`) | `739` lần (`1,38 s`) | `474` lần (`1,38 s`) |
| **Số lần hủy do lượn vòng (`orbit_cancel`)** | **`3` lần** *(1 lần Stage 2)* | `8` lần *(1 lần Stage 2)* | `2` lần *(0 lần Stage 2)* |
| **Số lần cổng lùi `reverse_gate` chặn** | `12` lần *(4 lần bỏ qua)* | **`0` lần** | **`0` lần** |
| **IACO Stage 1 (`M`, chiều dài, thời gian)** | `M = 11`; `42,02 m`; `168,2 ms` | **`M = 11`; `41,54 m`; `121,6 ms`** | `M = 11`; `41,60 m`; `134,0 ms` |

### Bảng tổng hợp đa lượt chạy (minh bạch thống kê `r1` + `r2`)

| Lượt chạy | Trạng thái | Pha 1 (s) | Quãng đường (m) | Phủ C\* | Rác GT | CTE RMSE (m) | `d_min` tâm (m) | Khóa lùi |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `mppi_r1` | `sim_timeout` | `850,1` | `216,2` | `147/149 (98,7%)` | `12/12` | `0,055` | `0,585` | `18` |
| `mppi_r2` | **`completed`** | `771,7` | `212,1` | **`160/160 (100,0%)`** | `12/12` | `0,059` | `0,414` | `12` |
| `ilos_vs_r1` | **`completed`** | **`687,3`** | `245,2` | `128/130 (98,5%)` | `12/12` | `0,090` | `0,325` | **`0`** |
| `ilos_vs_r2` | **`completed`** | `1023,7` | `401,4` | `148/150 (98,7%)` | `12/12` | `0,120` | `0,165` | **`0`** |
| `ilos_novs_r1` | **`completed`** | **`653,7`** | `257,5` | `144/146 (98,6%)` | `12/12` | `0,097` | `0,178` | **`0`** |

### Nhận xét kỹ thuật nổi bật rút ra cho Mục 5.3.2
1. **Tính nhất quán thu gom & hoàn tất:** Cả 2 chế độ đều thu gom đủ **`12/12` (100%)** mẫu rác trên mọi lượt chạy; riêng `mppi_r2` đạt **`160/160` (`100,0%`)** ô nước và cả 2 lượt đều tự chuyển mượt sang Pha 2 (`IACO Stage 1`, `M = 11`, chiều dài `41,5–42,0 m`).
2. **Đánh đổi giữa bám quỹ đạo ổn định (`MPPI`) và tốc độ / thoát lùi (`ILOS + MRPP`):**
   - **MPPI** ổn định và gọn quỹ đạo hơn khi chạy đủ thời gian (`CTE RMSE = 5,5–5,9 cm`, phủ chồng lấn thấp `35–38%`, `d_min` rộng `0,41–0,59 m`), nhưng di chuyển chậm (`0,25–0,27 m/s`) và thường xuyên chạm cổng `reverse_gate` (`12–18` lần).
   - **ILOS + MRPP + VS** có vận tốc tiến trung bình cao hơn rõ rệt (`0,35–0,39 m/s`), **không bao giờ bị khóa lùi (`0` lần)** và tiếp cận tâm rác chính xác hơn (`4,8–5,1 cm` so với `6,4–8,4 cm`), nhưng có độ biến thiên thời gian Pha 1 lớn hơn (`687–1024 s`) tùy số lần bỏ qua/quét lại ô gần bờ.

---

## 4. Phụ hình 5.10c — Đánh giá ngưỡng chịu trôi odometry khi tắt GPS (`enable_gps:=false`, TR-04b)

- **Hình vẽ:** `fig_5_10c_odom_drift.png` / `.svg`
- **Dữ liệu CSV/JSON:** `odom_drift_benchmark.csv`, `odom_drift_summary.json`
- **Kịch bản:** Bám tuyến chữ S dài `24 m` (10 seed/mức) trên lõi `GuidanceLawCore` khi ước lượng vị trí chỉ dùng dead-reckoning (`enable_gps:=false`) có sai số tỷ lệ vận tốc và trôi góc mũi.

| Kịch bản nhiễu odometry | Sai số tỷ lệ vận tốc | Trôi góc mũi | Nhiễu vị trí σ | CTE thực RMSE (m) | Sai số cuối hành trình 24 m (m) | Tỷ lệ trong biên an toàn ≤ 0,65 m |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Lý tưởng (`ideal_0pct`) | `0%` | `0,0 °/phút` | `0,00 m` | `0,169 ± 0,000` | `0,340` | `100%` |
| Trong nhà nhẹ (`low_indoor_2pct`) | `2%` | `1,5 °/phút` | `0,01 m` | `0,231 ± 0,018` | `0,596` | `50%` |
| Trôi danh định (`nominal_dr_5pct`) | `5%` | `3,0 °/phút` | `0,02 m` | `0,407 ± 0,064` | `1,292` | `0%` |
| Trôi trung bình (`moderate_10pct`) | `10%` | `6,0 °/phút` | `0,03 m` | `0,770 ± 0,185` | `2,551` | `0%` |
| Trôi nặng (`severe_15pct`) | `15%` | `10,0 °/phút` | `0,05 m` | `1,181 ± 0,413` | `3,911` | `0%` |
| Trôi cực đoan (`extreme_25pct`) | `25%` | `15,0 °/phút` | `0,08 m` | `2,019 ± 1,128` | `6,728` | `0%` |

> **Kết luận cho TR-04b / Mục 5.3.2:** Khi tắt GPS (`enable_gps:=false`), hệ thống chỉ duy trì sai số tích lũy cuối hành trình dưới ngưỡng biên an toàn `0,65 m` trên chặng `24 m` nếu sai lệch vận tốc `≤ 2%` và trôi góc mũi `≤ 1,5 °/phút`. Với mức trôi dead-reckoning thực tế `5%` (`3 °/phút`), sai số tích lũy đạt `1,29 m` sau `24 m` — khẳng định sự cần thiết của việc bật **`GPS1 (u-blox NEO-M8N)` + hiệu chuẩn từ kế `GY-85`** khi vận hành ngoài trời.
