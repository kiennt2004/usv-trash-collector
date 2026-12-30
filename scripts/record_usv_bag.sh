#!/usr/bin/env bash
# Ghi ros2 bag các topic cốt lõi của USV để debug & vẽ đồ thị báo cáo.
# Cách dùng:
#   ./scripts/record_usv_bag.sh              # lưu vào bags/usv_run_<timestamp>
#   ./scripts/record_usv_bag.sh ilos_test1   # lưu vào bags/usv_ilos_test1_<timestamp>
set -euo pipefail

LABEL="${1:-run}"
TS="$(date +%Y%m%d_%H%M%S)"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${HOME}/usv_data/bags/usv_${LABEL}_${TS}"

mkdir -p "${HOME}/usv_data/bags"
echo "[INFO] Đang ghi ros2 bag vào: ${OUT_DIR}"
echo "[INFO] Nhấn Ctrl+C để dừng ghi."

exec ros2 bag record -o "${OUT_DIR}" \
  /odom \
  /cmd_vel \
  /cmd_vel_nav \
  /usv/imu/data \
  /usv/mission_state \
  /usv/guidance_mode \
  /usv/env_state \
  /usv/camera_mount_state \
  /usv/target_trash_pose \
  /usv/stm32/bridge_status \
  /usv/rear_clear \
  /usv/reverse_blocked \
  /usv/auto_mode \
  /usv/person_alert \
  /usv/shore_emergency \
  /usv/coverage_grid
