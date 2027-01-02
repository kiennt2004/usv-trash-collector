#!/usr/bin/env bash
# ==============================================================================
# TRÌNH ĐIỀU PHỐI VẬN HÀNH TỰ HÀNH USV (THUYỀN THẬT PI 5 + STM32 & GAZEBO SIL)
# Bao gồm:
#   - Lệnh lõi : sim, real, start, stop
#   - Nhóm 2   : --bounds, --gps-box, --sweep, --cell-size, --phase2,
#                --heatmap, --fresh-heatmap
#   - Nhóm 3   : estop (phanh khẩn cấp chốt khóa), rc (trả lái RC giữ AI/Bag)
#   - Nhóm 4   : --tmux + attach (chống rớt SSH), --wifi-watchdog <IP>
#   - Nhóm 5   : Tự động cách ly ROS_DOMAIN_ID (sim=10 LOCALHOST, real=0 SUBNET),
#                rviz (trạm mặt đất từ xa), status [--watch] (bảng HUD terminal)
#   - Nhóm 6   : --ablation <mppi|ilos|ilos_vs>, --bag / --bag-full,
#                --rtf <hệ_số>, --ai-source <nguồn>, clean
# ==============================================================================
set -euo pipefail

SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
WS_DIR="$(cd "$(dirname "${SCRIPT_PATH}")/.." && pwd)"
_resolve_ai_dir() {
  local cand
  for cand in \
    "${HOME}/AI_Pi5/robot_trash_2" \
    "${HOME}/AI_Pi5" \
    "${HOME}/robot_trash_2/robot_trash_2"; do
    if [[ -f "${cand}/ros2_usv_ai/usv_ai_node.py" ]]; then
      echo "${cand}"
      return 0
    fi
  done
  echo "${HOME}/AI_Pi5/robot_trash_2"
}
AI_DIR="$(_resolve_ai_dir)"
AI_SCRIPT="${AI_DIR}/ros2_usv_ai/usv_ai_node.py"
AI_PYTHON="${AI_DIR}/.venv/bin/python3"
AI_PREVIEW_LAUNCHER="${WS_DIR}/scripts/usv_ai_with_preview.py"
STM32_PORT="${STM32_PORT:-/dev/ttyAMA0}"
STM32_BAUD="${STM32_BAUD:-921600}"
TMUX_SESSION="usv"

BAG_TOPICS_CORE=(
  /odom
  /cmd_vel
  /cmd_vel_nav
  /usv/imu/data
  /usv/mission_state
  /usv/guidance_mode
  /usv/env_state
  /usv/camera_mount_state
  /usv/target_trash_pose
  /usv/stm32/bridge_status
  /usv/rear_clear
  /usv/reverse_blocked
  /usv/auto_mode
  /usv/person_alert
  /usv/shore_emergency
  /usv/coverage_grid
  /gps/fix
  /gps/status
)

BAG_TOPICS_EXTRA=(
  /clock
  /tf
  /tf_static
  /plan
  /camera_obstacles
  /local_costmap/costmap
  /global_costmap/costmap
  /usv/mission_markers
)

source_ros() {
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${WS_DIR}/install/setup.bash"
  else
    echo "[LỖI] Chưa có ${WS_DIR}/install/setup.bash — hãy chạy 'colcon build' trước."
    exit 1
  fi
  set -u
}

setup_dds_env() {
  local default_dom="$1"
  local custom_dom="$2"
  local isolate_local="$3"

  if [[ -n "${custom_dom}" ]]; then
    export ROS_DOMAIN_ID="${custom_dom}"
  elif [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
    export ROS_DOMAIN_ID="${default_dom}"
  fi

  if [[ "${isolate_local}" == "true" ]]; then
    export ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"
  else
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
  fi
}

resolve_heatmap_path() {
  local raw="$1"
  if [[ -z "${raw}" ]]; then
    echo "${HOME}/usv_data/heatmap/usv_trash_heatmap.json"
  elif [[ "${raw}" == */* ]]; then
    # Mở rộng ~ nếu có
    echo "${raw/#\~/${HOME}}"
  else
    [[ "${raw}" != *.json ]] && raw="${raw}.json"
    echo "${HOME}/usv_data/heatmap/${raw}"
  fi
}

backup_fresh_heatmap() {
  local hm_path="$1"
  mkdir -p "$(dirname "${hm_path}")"
  if [[ -f "${hm_path}" ]]; then
    local bak="${hm_path}.bak_$(date +%Y%m%d_%H%M%S)"
    mv -f "${hm_path}" "${bak}"
    echo "[HEATMAP] Đã sao lưu bản đồ nhiệt cũ -> ${bak} (bắt đầu học mới từ Pha 1)."
  else
    echo "[HEATMAP] Chưa có file cũ tại ${hm_path} -> bắt đầu bản đồ nhiệt mới."
  fi
}

build_override_params_yaml() {
  local base_yaml="$1"
  local out_yaml="$2"
  local bounds="$3"
  local gps_box="$4"
  local sweep="$5"
  local cell_size="$6"
  local phase2="$7"
  local heatmap_file="$8"
  local ablation="$9"

  python3 - "${base_yaml}" "${out_yaml}" "${bounds}" "${gps_box}" "${sweep}" \
            "${cell_size}" "${phase2}" "${heatmap_file}" "${ablation}" <<'PYEOF'
import sys
import yaml

(
    base_yaml,
    out_yaml,
    bounds,
    gps_box,
    sweep,
    cell_size,
    phase2,
    heatmap_file,
    ablation,
) = sys.argv[1:10]

with open(base_yaml, "r", encoding="utf-8") as f:
    data = yaml.safe_load(f) or {}

mm = data.setdefault("mission_manager", {}).setdefault("ros__parameters", {})
gn = data.setdefault("guidance_node", {}).setdefault("ros__parameters", {})

bounds = bounds.strip()
if bounds:
    # Hỗ trợ cả dạng "0,10,-5,5", "0, 10, -5, 5,", "0 10 -5 5" và viết tắt "10x10" (-> 0,10,-5,5)
    import re as _re
    m_wh = _re.fullmatch(r"([0-9]+(?:\.[0-9]+)?)\s*[xX×]\s*([0-9]+(?:\.[0-9]+)?)", bounds)
    if m_wh:
        w_m, h_m = float(m_wh.group(1)), float(m_wh.group(2))
        parts = [0.0, w_m, -0.5 * h_m, 0.5 * h_m]
    else:
        tokens = [t for t in _re.split(r"[\s,;]+", bounds) if t]
        try:
            parts = [float(t) for t in tokens]
        except ValueError as exc:
            raise SystemExit(
                f"[LỖI] --bounds '{bounds}' không hợp lệ ({exc})! "
                "Dùng dạng 'x0,x1,y0,y1' (vd: 0,10,-5,5) hoặc '10x10'."
            )
    if len(parts) != 4 or parts[1] <= parts[0] or parts[3] <= parts[2]:
        raise SystemExit(
            f"[LỖI] --bounds '{bounds}' không hợp lệ! Cần 'x_min,x_max,y_min,y_max' với max > min (vd: 0,10,-5,5)."
        )
    mm["mission_x_min"] = parts[0]
    mm["mission_x_max"] = parts[1]
    mm["mission_y_min"] = parts[2]
    mm["mission_y_max"] = parts[3]

gps_box = gps_box.strip()
if gps_box:
    import re as _re
    gtokens = [t for t in _re.split(r"[\s,;]+", gps_box) if t]
    try:
        gparts = [float(t) for t in gtokens]
    except ValueError as exc:
        raise SystemExit(
            f"[LỖI] --gps-box '{gps_box}' không hợp lệ ({exc})! Cần 'lat0,lon0,lat1,lon1'."
        )
    if len(gparts) != 4:
        raise SystemExit(
            f"[LỖI] --gps-box '{gps_box}' không hợp lệ! Cần 'lat0,lon0,lat1,lon1'."
        )
    lat_min, lat_max = min(gparts[0], gparts[2]), max(gparts[0], gparts[2])
    lon_min, lon_max = min(gparts[1], gparts[3]), max(gparts[1], gparts[3])
    mm["datum_lat_deg"] = lat_min
    mm["datum_lon_deg"] = lon_min
    mm["corner_min_lat_deg"] = lat_min
    mm["corner_min_lon_deg"] = lon_min
    mm["corner_max_lat_deg"] = lat_max
    mm["corner_max_lon_deg"] = lon_max

if sweep:
    if sweep not in ("x", "y"):
        raise SystemExit(f"[LỖI] --sweep '{sweep}' phải là 'x' hoặc 'y'.")
    mm["sweep_axis"] = sweep


class _QuotedStr(str):
    pass


def _quoted_str_representer(dumper, val):
    return dumper.represent_scalar("tag:yaml.org,2002:str", str(val), style='"')


yaml.SafeDumper.add_representer(_QuotedStr, _quoted_str_representer)
if "sweep_axis" in mm:
    mm["sweep_axis"] = _QuotedStr(mm["sweep_axis"])
if "heatmap_save_path" in mm:
    mm["heatmap_save_path"] = _QuotedStr(mm["heatmap_save_path"])

if cell_size:
    cs = float(cell_size)
    if cs <= 0.15 or cs > 5.0:
        raise SystemExit(f"[LỖI] --cell-size '{cell_size}' phải nằm trong (0.15..5.0] m.")
    mm["coverage_cell_size_m"] = cs
    mm["covered_brush_radius_m"] = round(cs * (0.75 / 0.90), 3)

if phase2 == "true":
    mm["skip_phase1_if_heatmap_exists"] = True

if heatmap_file:
    mm["heatmap_save_path"] = heatmap_file

if ablation == "ilos":
    gn["enable_coaxial_capture"] = False
elif ablation == "ilos_vs":
    gn["enable_coaxial_capture"] = True

with open(out_yaml, "w", encoding="utf-8") as f:
    yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
PYEOF
}

build_rtf_world_sdf() {
  local src_sdf="$1"
  local out_sdf="$2"
  local rtf="$3"

  python3 - "${src_sdf}" "${out_sdf}" "${rtf}" <<'PYEOF'
import re
import sys

src_sdf, out_sdf, rtf_str = sys.argv[1:4]
rtf = float(rtf_str)
if rtf <= 0.0 or rtf > 20.0:
    raise SystemExit(f"[LỖI] --rtf '{rtf_str}' phải nằm trong (0.0..20.0].")

txt = open(src_sdf, "r", encoding="utf-8").read()
m = re.search(r"<max_step_size>\s*([0-9.eE+-]+)\s*</max_step_size>", txt)
dt = float(m.group(1)) if m else 0.002
rate = max(50, int(round(rtf / dt)))

txt = re.sub(
    r"<real_time_factor>[^<]+</real_time_factor>",
    f"<real_time_factor>{rtf:.2f}</real_time_factor>",
    txt,
    count=1,
)
txt = re.sub(
    r"<real_time_update_rate>[^<]+</real_time_update_rate>",
    f"<real_time_update_rate>{rate}</real_time_update_rate>",
    txt,
    count=1,
)
with open(out_sdf, "w", encoding="utf-8") as f:
    f.write(txt)
PYEOF
}

start_bag_recorder() {
  local mode="$1"    # none | core | full
  local label="$2"
  if [[ "${mode}" == "none" ]]; then
    echo ""
    return
  fi
  local ts
  ts="$(date +%Y%m%d_%H%M%S)"
  local out_dir="${HOME}/usv_data/bags/usv_${label}_${ts}"
  mkdir -p "${HOME}/usv_data/bags"

  local topics=("${BAG_TOPICS_CORE[@]}")
  if [[ "${mode}" == "full" ]]; then
    topics+=("${BAG_TOPICS_EXTRA[@]}")
  fi

  echo "[BAG] Đang ghi ros2 bag (${mode}, ${#topics[@]} topics) -> ${out_dir}" >&2
  ros2 bag record -o "${out_dir}" "${topics[@]}" >/dev/null 2>&1 &
  echo "$!"
}

parse_domain_only() {
  local dom=""
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --domain) dom="${2:-}"; shift 2 ;;
      --domain=*) dom="${1#*=}"; shift ;;
      *) shift ;;
    esac
  done
  echo "${dom}"
}

# ==============================================================================
# CÁC LỆNH ĐIỀU KHIỂN TRẠNG THÁI (start / stop / estop / rc) — ĐỒNG BỘ RCLPY NHANH
# ==============================================================================
_usv_ctl_action() {
  local action="$1"
  source_ros
  python3 - "${action}" <<'PYEOF'
import os
import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

action = sys.argv[1]
rclpy.init()
node = Node("usv_quick_ctl")

pub_auto = node.create_publisher(Bool, "/usv/auto_mode", 10)
pub_person = node.create_publisher(Bool, "/usv/person_alert", 10)
pub_estop = node.create_publisher(Bool, "/usv/emergency_stop", 10)
pub_cmd = node.create_publisher(Twist, "/cmd_vel", 10)
cli_k1 = node.create_client(SetBool, "/usv/set_relay_k1")
cli_arm = node.create_client(SetBool, "/usv/set_arm")


def spin_wait(sec: float) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.04)


def call_bool(cli, val: bool, label: str) -> None:
    if not cli.wait_for_service(timeout_sec=1.5):
        print(f"  [WARN] Service {label} chưa sẵn sàng (bỏ qua).")
        return
    req = SetBool.Request()
    req.data = bool(val)
    fut = cli.call_async(req)
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.04)
    if fut.done() and fut.result() is not None:
        r = fut.result()
        print(f"  [{label}] success={r.success} | {r.message}")


try:
    # Chờ DDS ghép cặp đầy đủ với tất cả node nhận /usv/auto_mode:
    # real (DOMAIN!=10) có 5 node: mission_manager, guidance, reverse_gate, stm32_bridge, camera_pan_bridge
    # sim  (DOMAIN==10) có 4 node: mission_manager, guidance, reverse_gate, camera_pan_bridge
    expected_subs = 4 if os.environ.get("ROS_DOMAIN_ID", "0") == "10" else 5
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 2.5:
        rclpy.spin_once(node, timeout_sec=0.05)
        if pub_auto.get_subscription_count() >= expected_subs:
            break
    spin_wait(0.15)
    n_sub = pub_auto.get_subscription_count()
    if n_sub < expected_subs:
        print(f"  [WARN] /usv/auto_mode mới thấy {n_sub}/{expected_subs} node (có thể 1 node chưa khởi động xong).")

    if action == "start":
        for _ in range(4):
            pub_person.publish(Bool(data=False))
            pub_estop.publish(Bool(data=False))
            spin_wait(0.06)
        call_bool(cli_k1, True, "/usv/set_relay_k1")
        call_bool(cli_arm, True, "/usv/set_arm")
        for _ in range(5):
            pub_auto.publish(Bool(data=True))
            spin_wait(0.08)
    elif action in ("stop", "rc"):
        for _ in range(4):
            pub_auto.publish(Bool(data=False))
            pub_cmd.publish(Twist())
            spin_wait(0.05)
        call_bool(cli_arm, False, "/usv/set_arm")
        call_bool(cli_k1, False, "/usv/set_relay_k1")
    elif action == "estop":
        for _ in range(5):
            pub_person.publish(Bool(data=True))
            pub_estop.publish(Bool(data=True))
            pub_auto.publish(Bool(data=False))
            pub_cmd.publish(Twist())
            spin_wait(0.04)
        call_bool(cli_arm, False, "/usv/set_arm")
        call_bool(cli_k1, False, "/usv/set_relay_k1")
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PYEOF
}

cmd_start() {
  local dom
  dom="$(parse_domain_only "$@")"
  setup_dds_env "0" "${dom}" "false"
  echo "[USV] (DOMAIN=${ROS_DOMAIN_ID}) Xóa chốt E-Stop cũ, đóng Relay K1 -> Auto, mở ARM & bật tự hành..."
  _usv_ctl_action "start"
  echo "[USV] Đã kích hoạt chế độ tự hành."
}

cmd_stop() {
  local dom
  dom="$(parse_domain_only "$@")"
  setup_dds_env "0" "${dom}" "false"
  echo "[USV] (DOMAIN=${ROS_DOMAIN_ID}) Dừng tự hành, DISARM và trả Relay K1 về tay cầm RC..."
  _usv_ctl_action "stop" || true
  echo "[USV] Đã dừng an toàn."
}

cmd_estop() {
  local dom
  dom="$(parse_domain_only "$@")"
  setup_dds_env "0" "${dom}" "false"
  echo "[E-STOP] (DOMAIN=${ROS_DOMAIN_ID}) PHANH KHẨN CẤP! Khóa cứng BTS7960 & trả K1 về RC ngay lập tức..."
  _usv_ctl_action "estop" || true
  echo "[E-STOP] Đã chốt khóa khẩn cấp và nhả K1 -> RC. (Khi hết nguy hiểm, chạy 'start' để mở lại.)"
}

cmd_rc() {
  local dom
  dom="$(parse_domain_only "$@")"
  setup_dds_env "0" "${dom}" "false"
  echo "[RC MODE] (DOMAIN=${ROS_DOMAIN_ID}) Trả quyền lái cho tay cầm FlySky RC (giữ nguyên Camera AI, EKF & Rosbag)..."
  _usv_ctl_action "rc" || true
  echo "[RC MODE] Sẵn sàng lái tay bằng RC. Gõ '${SCRIPT_PATH} start' bất kỳ lúc nào để tự hành tiếp."
}

# ==============================================================================
# NHÓM 5: BẢNG HUD TRẠNG THÁI (status [--watch]) & TRẠM MẶT ĐẤT (rviz)
# ==============================================================================
cmd_status() {
  local watch="false"
  local dom=""
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --watch|-w) watch="true"; shift ;;
      --domain)   dom="${2:-}"; shift 2 ;;
      --domain=*) dom="${1#*=}"; shift ;;
      --sim)      dom="10"; shift ;;
      *) echo "[LỖI] Tham số status không hợp lệ: $1"; exit 1 ;;
    esac
  done

  source_ros
  local isolate="false"
  [[ "${dom}" == "10" ]] && isolate="true"
  setup_dds_env "0" "${dom}" "${isolate}"

  python3 - "${watch}" <<'PYEOF'
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import Bool, String
from usv_interfaces.msg import MountPoseState

watch_mode = sys.argv[1].lower() == "true"


def read_pi_health() -> str:
  parts = []
  tfile = Path("/sys/class/thermal/thermal_zone0/temp")
  if tfile.exists():
    try:
      c = int(tfile.read_text().strip()) / 1000.0
      parts.append(f"CPU={c:.1f}°C")
    except Exception:
      pass
  try:
    out = subprocess.check_output(["vcgencmd", "get_throttled"], stderr=subprocess.DEVNULL, text=True).strip()
    parts.append(out)
  except Exception:
    pass
  return " | ".join(parts) if parts else "N/A (WSL2/PC)"


class StatusHUD(Node):
  def __init__(self):
    super().__init__("usv_status_hud")
    self.mstate = "---"
    self.gmode = "---"
    self.bridge = {}
    self.pose = None
    self.cmd = (0.0, 0.0)
    self.mount = None
    self.rev_blocked = None
    self.person = False
    self.shore = False
    self.cov = None
    self.gps = None

    tl_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.create_subscription(String, "/usv/mission_state", lambda m: setattr(self, "mstate", m.data), 10)
    self.create_subscription(String, "/usv/guidance_mode", lambda m: setattr(self, "gmode", m.data), 10)
    self.create_subscription(String, "/usv/stm32/bridge_status", self._on_bridge, 10)
    self.create_subscription(String, "/gps/status", self._on_gps, 10)
    self.create_subscription(Odometry, "/odom", self._on_odom, 10)
    self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "cmd", (m.linear.x, m.angular.z)), 10)
    self.create_subscription(MountPoseState, "/usv/camera_mount_state", lambda m: setattr(self, "mount", m), 10)
    self.create_subscription(Bool, "/usv/reverse_blocked", lambda m: setattr(self, "rev_blocked", bool(m.data)), 10)
    self.create_subscription(Bool, "/usv/person_alert", lambda m: setattr(self, "person", bool(m.data)), 10)
    self.create_subscription(Bool, "/usv/shore_emergency", lambda m: setattr(self, "shore", bool(m.data)), 10)
    self.create_subscription(OccupancyGrid, "/usv/coverage_grid", self._on_grid, tl_qos)

  def _on_bridge(self, msg: String):
    try:
      self.bridge = json.loads(msg.data)
    except Exception:
      self.bridge = {"raw": msg.data}

  def _on_gps(self, msg: String):
    try:
      self.gps = json.loads(msg.data)
    except Exception:
      self.gps = None

  def _on_odom(self, msg: Odometry):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
    self.pose = (p.x, p.y, yaw, msg.twist.twist.linear.x, msg.twist.twist.angular.z)

  def _on_grid(self, msg: OccupancyGrid):
    covered = sum(1 for v in msg.data if v == 0)
    blocked = sum(1 for v in msg.data if v >= 99)
    unvisited = len(msg.data) - covered - blocked
    water = covered + unvisited
    pct = (100.0 * covered / water) if water > 0 else 0.0
    self.cov = (covered, water, blocked, pct)

  def render(self) -> str:
    nodes = [n for n in self.get_node_names() if n != "usv_status_hud"]
    dom = os.environ.get("ROS_DOMAIN_ID", "0")
    disc = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    pose_s = (
      f"x={self.pose[0]:+6.2f}m, y={self.pose[1]:+6.2f}m, yaw={self.pose[2]:+6.1f}° | odom_v=({self.pose[3]:+.2f}m/s, {self.pose[4]:+.2f}rad/s)"
      if self.pose else "Chưa nhận /odom"
    )
    mount_s = (
      f"pan={math.degrees(self.mount.pan_angle_rad):+5.1f}° ({'MOVING' if self.mount.is_pan_moving else 'SETTLED'}) | "
      f"roll={math.degrees(self.mount.roll_rad):+5.1f}°, pitch={math.degrees(self.mount.pitch_rad):+5.1f}°"
      if self.mount else "Chưa nhận /usv/camera_mount_state"
    )
    if self.bridge:
      arm_s = "ARMED" if self.bridge.get("armed_req") else "DISARMED"
      dry_s = " [DRY-RUN]" if self.bridge.get("dry_run") else ""
      imu_age = self.bridge.get("imu_age_sec")
      imu_s = f"{imu_age:.3f}s" if isinstance(imu_age, (int, float)) else "N/A"
      br_s = f"{arm_s}{dry_s} | estop={self.bridge.get('emergency_stop')} | tx={self.bridge.get('tx_manual_count')} rx={self.bridge.get('rx_attitude_count')} | imu_age={imu_s}"
    else:
      br_s = "Không chạy (chế độ Gazebo Sim hoặc chưa bật bridge)"
    cov_s = (
      f"{self.cov[0]}/{self.cov[1]} ô mặt nước ({self.cov[3]:5.1f}%) | vật cản/bờ={self.cov[2]} ô"
      if self.cov else "Chưa nhận /usv/coverage_grid"
    )
    rev_s = "BLOCKED (Khóa lùi)" if self.rev_blocked else ("CLEAR (Cho phép)" if self.rev_blocked is False else "---")
    if self.gps:
      g_tag = ("DRY-RUN " if self.gps.get("dry_run") else "") + str(self.gps.get("fix_type", "NO_FIX"))
      g_ll = f"{self.gps['lat']:.6f}, {self.gps['lon']:.6f}" if self.gps.get("lat") is not None else "---"
      gps_s = f"{g_tag} | sats={self.gps.get('sats', 0)} hdop={self.gps.get('hdop', '---')} | ({g_ll})"
    else:
      gps_s = "Chưa bật (thêm --gps khi chạy real)"
    lines = [
      "============================================================================",
      f" USV TELEMETRY HUD | DOMAIN={dom} ({disc}) | Active Nodes={len(nodes)} | {time.strftime('%H:%M:%S')}",
      "============================================================================",
      f" [Nhiệm vụ]  FSM State : {self.mstate:<28s} | Guidance : {self.gmode}",
      f" [STM32]     Bridge    : {br_s}",
      f" [GPS]       NEO-M8/10 : {gps_s}",
      f" [Định vị]   Pose/Odom : {pose_s}",
      f" [Lệnh lái]  /cmd_vel  : vx={self.cmd[0]:+6.3f} m/s | wz={self.cmd[1]:+6.3f} rad/s",
      f" [Cổ xoay]   Camera/IMU: {mount_s}",
      f" [An toàn]   Cổng lùi  : {rev_s} | person_alert={self.person} | shore_emerg={self.shore}",
      f" [Phủ C*]    Tiến độ   : {cov_s}",
      f" [Phần cứng] Pi Health : {read_pi_health()}",
      "============================================================================",
    ]
    return "\n".join(lines)


def main():
  rclpy.init()
  hud = StatusHUD()
  try:
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.65:
      rclpy.spin_once(hud, timeout_sec=0.05)
    if not watch_mode:
      print(hud.render())
      return
    while True:
      t_loop = time.monotonic()
      while time.monotonic() - t_loop < 1.0:
        rclpy.spin_once(hud, timeout_sec=0.08)
      sys.stdout.write("\033[2J\033[H" + hud.render() + "\n(Nhấn Ctrl+C để thoát bảng giám sát)\n")
      sys.stdout.flush()
  except KeyboardInterrupt:
    pass
  finally:
    hud.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()


if __name__ == "__main__":
  main()
PYEOF
}

cmd_map() {
  local dom=""
  local gport="auto"
  local gbaud="9600"
  local gdry="false"
  local wport="8088"
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --dry-run)    gdry="true"; shift ;;
      --gps-port)   gport="${2:-auto}"; shift 2 ;;
      --gps-port=*) gport="${1#*=}"; shift ;;
      --gps-baud)   gbaud="${2:-9600}"; shift 2 ;;
      --gps-baud=*) gbaud="${1#*=}"; shift ;;
      --web-port)   wport="${2:-8088}"; shift 2 ;;
      --web-port=*) wport="${1#*=}"; shift ;;
      --domain)     dom="${2:-}"; shift 2 ;;
      --domain=*)   dom="${1#*=}"; shift ;;
      *) echo "[LỖI] Tham số map không hợp lệ: $1"; exit 1 ;;
    esac
  done

  source_ros
  setup_dds_env "0" "${dom}" "false"
  local ip
  ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
  echo "[GPS MAP] Mở trình duyệt tại: http://${ip:-localhost}:${wport} (hoặc http://localhost:${wport})"
  echo "[GPS MAP] Nhấn Ctrl+C để dừng."
  local nmea_pid=""
  trap '[[ -n "${nmea_pid}" ]] && kill -TERM "${nmea_pid}" 2>/dev/null || true' INT TERM EXIT
  ros2 run usv_navigation gps_nmea_node --ros-args \
    -p "port:=${gport}" -p "baud:=${gbaud}" -p "force_dry_run:=${gdry}" &
  nmea_pid=$!
  ros2 run usv_navigation gps_web_map --ros-args -p "port:=${wport}"
}

cmd_rviz() {
  local dom=""
  local sim_time="false"
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --sim)      sim_time="true"; dom="${dom:-10}"; shift ;;
      --domain)   dom="${2:-}"; shift 2 ;;
      --domain=*) dom="${1#*=}"; shift ;;
      *) echo "[LỖI] Tham số rviz không hợp lệ: $1"; exit 1 ;;
    esac
  done

  source_ros
  local isolate="false"
  [[ "${sim_time}" == "true" && "${dom}" == "10" ]] && isolate="true"
  setup_dds_env "0" "${dom}" "${isolate}"

  if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    echo "[CẢNH BÁO] Không phát hiện màn hình GUI (\$DISPLAY trống). Hãy chạy 'usv rviz' trên Laptop (WSL2/Ubuntu), không chạy trực tiếp qua SSH Pi 5."
    return 1
  fi
  if ! command -v rviz2 >/dev/null 2>&1; then
    echo "[LỖI] Máy chưa cài rviz2."
    return 1
  fi
  local rviz_cfg
  rviz_cfg="$(ros2 pkg prefix usv_navigation)/share/usv_navigation/rviz/usv_nav2.rviz"
  echo "[GROUND STATION] Mở RViz2 kết nối DOMAIN=${ROS_DOMAIN_ID} (${ROS_AUTOMATIC_DISCOVERY_RANGE}, use_sim_time=${sim_time})..."
  ros2 run rviz2 rviz2 -d "${rviz_cfg}" --ros-args -p "use_sim_time:=${sim_time}"
}

cmd_attach() {
  if ! command -v tmux >/dev/null 2>&1; then
    echo "[LỖI] Máy chưa cài tmux (cài bằng: sudo apt install -y tmux)."
    return 1
  fi
  if ! tmux has-session -t "${TMUX_SESSION}" 2>/dev/null; then
    echo "[LỖI] Hiện không có phiên tmux '${TMUX_SESSION}' nào đang chạy."
    return 1
  fi
  tmux attach-session -t "${TMUX_SESSION}"
}

# ==============================================================================
# NHÓM 6: DỌN SẠCH TIẾN TRÌNH TREO (clean)
# ==============================================================================
cmd_clean() {
  echo "[CLEAN] Đang dọn sạch toàn bộ tiến trình Gazebo, ROS 2 USV, Camera AI, Rosbag và tmux '${TMUX_SESSION}'..."
  local self_pid="$$"
  local parent_pid="${PPID:-0}"

  if command -v tmux >/dev/null 2>&1 && tmux has-session -t "${TMUX_SESSION}" 2>/dev/null; then
    tmux kill-session -t "${TMUX_SESSION}" 2>/dev/null || true
    echo "  -> Đã đóng phiên tmux '${TMUX_SESSION}'."
  fi

  local patterns=(
    "gz sim"
    "usv_nav_sim.launch.py"
    "usv_stm32_real.launch.py"
    "canal_sim.launch.py"
    "usv_ai_node.py"
    "usv_ai_with_preview.py"
    "usv_camera_soak_autotune.py"
    "rpicam-vid"
    "raspberrypi_ipa_proxy"
    "ros2 bag record"
    "ros2 topic hz"
    "ros2 topic echo"
    "/usv_navigation/"
    "lifecycle_manager"
    "controller_server"
    "planner_server"
    "behavior_server"
    "bt_navigator"
    "ekf_node"
    "static_transform_publisher"
    "/usv_gazebo_sim/"
    "parameter_bridge"
  )
  for pat in "${patterns[@]}"; do
    while read -r pid; do
      [[ -z "${pid}" ]] && continue
      if [[ "${pid}" != "${self_pid}" && "${pid}" != "${parent_pid}" ]]; then
        kill -9 "${pid}" 2>/dev/null || true
      fi
    done < <(pgrep -f "${pat}" 2>/dev/null || true)
  done

  rm -f /tmp/usv_override_params_*.yaml /tmp/usv_canal_rtf_*.sdf 2>/dev/null || true
  echo "[CLEAN] Hoàn tất — hệ thống sạch 100%."
}

# ==============================================================================
# KHỞI ĐỘNG PHIÊN TMUX 4 KHUNG (NHÓM 4)
# ==============================================================================
launch_in_tmux() {
  local subcmd="$1"
  local dom="$2"
  shift 2

  if ! command -v tmux >/dev/null 2>&1; then
    echo "[LỖI] Máy chưa cài tmux! Hãy chạy: sudo apt install -y tmux"
    exit 1
  fi

  tmux has-session -t "${TMUX_SESSION}" 2>/dev/null && tmux kill-session -t "${TMUX_SESSION}" 2>/dev/null || true

  local quoted_args=""
  for a in "$@"; do
    quoted_args+=" $(printf '%q' "${a}")"
  done

  local status_flags="--watch"
  [[ -n "${dom}" ]] && status_flags+=" --domain ${dom}"
  [[ "${subcmd}" == "sim" && -z "${dom}" ]] && status_flags+=" --sim"

  local dom_hint=""
  [[ -n "${dom}" ]] && dom_hint=" --domain ${dom}"

  # Khung 0 (trái trên): Stack điều hướng chính
  tmux new-session -d -s "${TMUX_SESSION}" -n "usv_mission" \
    "bash -lc '$(printf '%q' "${SCRIPT_PATH}") ${subcmd} --_in-tmux${quoted_args}; echo \"[TMUX] Stack đã dừng. Nhấn Enter để đóng.\"; read -r'"

  # Khung 1 (phải trên): Bảng giám sát HUD liên tục
  tmux split-window -h -t "${TMUX_SESSION}:0.0" \
    "bash -lc 'sleep 3; $(printf '%q' "${SCRIPT_PATH}") status ${status_flags}'"

  # Khung 2 (phải dưới): Cửa sổ gõ lệnh điều khiển nhanh
  tmux split-window -v -t "${TMUX_SESSION}:0.1" \
    "bash -lc 'cd $(printf '%q' "${WS_DIR}"); source /opt/ros/jazzy/setup.bash; source install/setup.bash; cat <<BANNER
=======================================================
 BẢNG LỆNH NHANH USV (con trỏ đã sẵn ở đây!)
 - Bật tự hành : usv start${dom_hint}
 - Lái tay RC  : usv rc${dom_hint}
 - Phanh khẩn  : usv estop${dom_hint}
 - Dừng hẳn    : usv stop${dom_hint}
 - Rời (vẫn chạy): Ctrl+B rồi D | Vào lại: usv attach
=======================================================
BANNER
exec bash'"

  tmux select-pane -t "${TMUX_SESSION}:0.2"
  echo "[TMUX] Đã khởi tạo phiên '${TMUX_SESSION}'. Đang mở giao diện..."
  if [[ -t 0 && -t 1 ]]; then
    tmux attach-session -t "${TMUX_SESSION}"
  else
    echo "[TMUX] Đang chạy nền không có TTY. Kết nối bằng: ${SCRIPT_PATH} attach"
  fi
}

# ==============================================================================
# MÔ PHỎNG GAZEBO HARMONIC SIL (sim)
# ==============================================================================
cmd_sim() {
  local mode="ilos_mrpp"
  local view="gui"
  local bounds=""
  local gps_box=""
  local sweep=""
  local cell_size=""
  local phase2="false"
  local heatmap_arg=""
  local fresh_hm="false"
  local ablation=""
  local bag_mode="none"
  local bag_label="sim"
  local rtf=""
  local dom=""
  local lan="false"
  local use_tmux="false"
  local orig_args=("$@")

  while [[ $# -gt 0 ]]; do
    case "$1" in
      ilos_mrpp|mppi) mode="$1"; shift ;;
      gui)            view="gui"; shift ;;
      headless|--headless) view="headless"; shift ;;
      --bounds)       bounds="${2:-}"; shift 2 ;;
      --bounds=*)     bounds="${1#*=}"; shift ;;
      --gps-box)      gps_box="${2:-}"; shift 2 ;;
      --gps-box=*)    gps_box="${1#*=}"; shift ;;
      --sweep)        sweep="${2:-}"; shift 2 ;;
      --sweep=*)      sweep="${1#*=}"; shift ;;
      --cell-size)    cell_size="${2:-}"; shift 2 ;;
      --cell-size=*)  cell_size="${1#*=}"; shift ;;
      --phase2)       phase2="true"; shift ;;
      --heatmap)      heatmap_arg="${2:-}"; shift 2 ;;
      --heatmap=*)    heatmap_arg="${1#*=}"; shift ;;
      --fresh-heatmap) fresh_hm="true"; shift ;;
      --ablation)     ablation="${2:-}"; shift 2 ;;
      --ablation=*)   ablation="${1#*=}"; shift ;;
      --bag)
        bag_mode="core"
        if [[ $# -ge 2 && "${2}" != -* && "${2}" != "ilos_mrpp" && "${2}" != "mppi" && "${2}" != "gui" && "${2}" != "headless" ]]; then
          bag_label="$2"; shift 2
        else
          shift
        fi
        ;;
      --bag=*)        bag_mode="core"; bag_label="${1#*=}"; shift ;;
      --bag-full)
        bag_mode="full"
        if [[ $# -ge 2 && "${2}" != -* && "${2}" != "ilos_mrpp" && "${2}" != "mppi" && "${2}" != "gui" && "${2}" != "headless" ]]; then
          bag_label="$2"; shift 2
        else
          shift
        fi
        ;;
      --bag-full=*)   bag_mode="full"; bag_label="${1#*=}"; shift ;;
      --rtf)          rtf="${2:-}"; shift 2 ;;
      --rtf=*)        rtf="${1#*=}"; shift ;;
      --domain)       dom="${2:-}"; shift 2 ;;
      --domain=*)     dom="${1#*=}"; shift ;;
      --lan)          lan="true"; shift ;;
      --tmux)         use_tmux="true"; shift ;;
      --_in-tmux)     use_tmux="false"; shift ;;
      *) echo "[LỖI] Tham số sim không hợp lệ: $1"; exit 1 ;;
    esac
  done

  if [[ "${use_tmux}" == "true" ]]; then
    local filtered=()
    for a in "${orig_args[@]}"; do [[ "${a}" != "--tmux" ]] && filtered+=("${a}"); done
    launch_in_tmux "sim" "${dom}" "${filtered[@]}"
    return
  fi

  case "${ablation}" in
    "") ;;
    mppi)    mode="mppi" ;;
    ilos|ilos_vs) mode="ilos_mrpp" ;;
    *) echo "[LỖI] --ablation '${ablation}' phải là một trong: mppi, ilos, ilos_vs"; exit 1 ;;
  esac

  source_ros
  local isolate="true"
  [[ "${lan}" == "true" ]] && isolate="false"
  setup_dds_env "10" "${dom}" "${isolate}"

  local hm_resolved=""
  if [[ -n "${heatmap_arg}" || "${fresh_hm}" == "true" ]]; then
    hm_resolved="$(resolve_heatmap_path "${heatmap_arg}")"
    [[ "${fresh_hm}" == "true" ]] && backup_fresh_heatmap "${hm_resolved}"
  fi

  local base_nav_yaml
  base_nav_yaml="$(ros2 pkg prefix usv_navigation)/share/usv_navigation/config/nav2_params.yaml"
  local tmp_yaml="/tmp/usv_override_params_$$.yaml"
  build_override_params_yaml "${base_nav_yaml}" "${tmp_yaml}" \
    "${bounds}" "${gps_box}" "${sweep}" "${cell_size}" "${phase2}" "${hm_resolved}" "${ablation}"

  local world_arg=""
  local tmp_sdf=""
  if [[ -n "${rtf}" ]]; then
    local src_sdf
    src_sdf="$(ros2 pkg prefix usv_gazebo_sim)/share/usv_gazebo_sim/worlds/canal_usv.sdf"
    tmp_sdf="/tmp/usv_canal_rtf_$$.sdf"
    build_rtf_world_sdf "${src_sdf}" "${tmp_sdf}" "${rtf}"
    world_arg="world:=${tmp_sdf}"
  fi

  local headless="false"
  local rviz="true"
  if [[ "${view}" == "headless" ]]; then
    headless="true"
    rviz="false"
  fi

  _USV_SIM_BAG_PID=""
  _USV_SIM_PID=""
  _USV_SIM_TMP_YAML="${tmp_yaml}"
  _USV_SIM_TMP_SDF="${tmp_sdf}"
  _USV_SIM_CLEANED=0
  cleanup_sim() {
    [[ "${_USV_SIM_CLEANED:-0}" -eq 1 ]] && return
    _USV_SIM_CLEANED=1
    echo ""
    echo "[USV SIM] Đang đóng mô phỏng & lưu dữ liệu..."
    [[ -n "${_USV_SIM_BAG_PID:-}" ]] && kill -TERM "${_USV_SIM_BAG_PID}" 2>/dev/null || true
    [[ -n "${_USV_SIM_PID:-}" ]] && kill -TERM "${_USV_SIM_PID}" 2>/dev/null || true
    for _ in 1 2 3; do
      local alive=0
      [[ -n "${_USV_SIM_BAG_PID:-}" ]] && kill -0 "${_USV_SIM_BAG_PID}" 2>/dev/null && alive=1
      [[ -n "${_USV_SIM_PID:-}" ]] && kill -0 "${_USV_SIM_PID}" 2>/dev/null && alive=1
      [[ "${alive}" -eq 0 ]] && break
      sleep 1
    done
    [[ -n "${_USV_SIM_BAG_PID:-}" ]] && kill -KILL "${_USV_SIM_BAG_PID}" 2>/dev/null || true
    [[ -n "${_USV_SIM_PID:-}" ]] && kill -KILL "${_USV_SIM_PID}" 2>/dev/null || true
    wait 2>/dev/null || true
    rm -f "${_USV_SIM_TMP_YAML:-}" "${_USV_SIM_TMP_SDF:-}" 2>/dev/null || true
  }
  trap cleanup_sim INT TERM EXIT

  _USV_SIM_BAG_PID="$(start_bag_recorder "${bag_mode}" "${bag_label}")"

  echo "[USV SIM] DOMAIN=${ROS_DOMAIN_ID} (${ROS_AUTOMATIC_DISCOVERY_RANGE}) | mode=${mode} ${ablation:+(ablation=${ablation})} | headless=${headless} ${rtf:+| RTF=${rtf}x}"
  local launch_args=(
    "controller_mode:=${mode}"
    "headless:=${headless}"
    "rviz:=${rviz}"
    "params_file:=${tmp_yaml}"
  )
  [[ -n "${world_arg}" ]] && launch_args+=("${world_arg}")

  ros2 launch usv_navigation usv_nav_sim.launch.py "${launch_args[@]}" &
  _USV_SIM_PID=$!
  wait "${_USV_SIM_PID}"
}

# ==============================================================================
# THUYỀN THẬT RASPBERRY PI 5 + STM32F407 (real)
# ==============================================================================
cmd_real() {
  local dry_run="false"
  local with_ai="true"
  local ai_source="picam"
  local ai_rate_hz="8.0"
  local ai_web_port="8089"
  local gps="false"
  local usb_gps="false"
  local gps_port="auto"
  local gps_baud="9600"
  local gps_dry="false"
  local gps_map="true"
  local trip_log="true"
  local auto_arm="false"
  local mode="ilos_mrpp"
  local port="${STM32_PORT}"
  local baud="${STM32_BAUD}"
  local bounds=""
  local gps_box=""
  local sweep=""
  local cell_size=""
  local phase2="false"
  local heatmap_arg=""
  local fresh_hm="false"
  local ablation=""
  local bag_mode="none"
  local bag_label="real"
  local wifi_ip=""
  local dom=""
  local use_tmux="false"
  local orig_args=("$@")

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --dry-run)      dry_run="true"; shift ;;
      --no-ai)        with_ai="false"; shift ;;
      --ai-source)    ai_source="${2:-}"; shift 2 ;;
      --ai-source=*)  ai_source="${1#*=}"; shift ;;
      --ai-rate-hz)   ai_rate_hz="${2:-8.0}"; shift 2 ;;
      --ai-rate-hz=*) ai_rate_hz="${1#*=}"; shift ;;
      --ai-web-port)   ai_web_port="${2:-8089}"; shift 2 ;;
      --ai-web-port=*) ai_web_port="${1#*=}"; shift ;;
      --no-ai-preview) ai_web_port="0"; shift ;;
      --gps)          gps="true"; gps_map="true"; shift ;;
      --gps-port)     gps="true"; usb_gps="true"; gps_port="${2:-auto}"; shift 2 ;;
      --gps-port=*)   gps="true"; usb_gps="true"; gps_port="${1#*=}"; shift ;;
      --gps-baud)     gps_baud="${2:-9600}"; shift 2 ;;
      --gps-baud=*)   gps_baud="${1#*=}"; shift ;;
      --gps-dry-run)  gps="true"; usb_gps="true"; gps_dry="true"; gps_map="true"; shift ;;
      --map)          gps_map="true"; shift ;;
      --no-map)       gps_map="false"; shift ;;
      --no-trip-log)  trip_log="false"; shift ;;
      --arm)          auto_arm="true"; shift ;;
      --port)         port="${2:-}"; shift 2 ;;
      --port=*)       port="${1#*=}"; shift ;;
      --baud)         baud="${2:-}"; shift 2 ;;
      --baud=*)       baud="${1#*=}"; shift ;;
      ilos_mrpp|mppi) mode="$1"; shift ;;
      --bounds)       bounds="${2:-}"; shift 2 ;;
      --bounds=*)     bounds="${1#*=}"; shift ;;
      --gps-box)      gps_box="${2:-}"; gps="true"; shift 2 ;;
      --gps-box=*)    gps_box="${1#*=}"; gps="true"; shift ;;
      --sweep)        sweep="${2:-}"; shift 2 ;;
      --sweep=*)      sweep="${1#*=}"; shift ;;
      --cell-size)    cell_size="${2:-}"; shift 2 ;;
      --cell-size=*)  cell_size="${1#*=}"; shift ;;
      --phase2)       phase2="true"; shift ;;
      --heatmap)      heatmap_arg="${2:-}"; shift 2 ;;
      --heatmap=*)    heatmap_arg="${1#*=}"; shift ;;
      --fresh-heatmap) fresh_hm="true"; shift ;;
      --ablation)     ablation="${2:-}"; shift 2 ;;
      --ablation=*)   ablation="${1#*=}"; shift ;;
      --bag)
        bag_mode="core"
        if [[ $# -ge 2 && "${2}" != -* && "${2}" != "ilos_mrpp" && "${2}" != "mppi" ]]; then
          bag_label="$2"; shift 2
        else
          shift
        fi
        ;;
      --bag=*)        bag_mode="core"; bag_label="${1#*=}"; shift ;;
      --bag-full)
        bag_mode="full"
        if [[ $# -ge 2 && "${2}" != -* && "${2}" != "ilos_mrpp" && "${2}" != "mppi" ]]; then
          bag_label="$2"; shift 2
        else
          shift
        fi
        ;;
      --bag-full=*)   bag_mode="full"; bag_label="${1#*=}"; shift ;;
      --wifi-watchdog)   wifi_ip="${2:-}"; shift 2 ;;
      --wifi-watchdog=*) wifi_ip="${1#*=}"; shift ;;
      --domain)       dom="${2:-}"; shift 2 ;;
      --domain=*)     dom="${1#*=}"; shift ;;
      --tmux)         use_tmux="true"; shift ;;
      --_in-tmux)     use_tmux="false"; shift ;;
      *) echo "[LỖI] Tham số real không hợp lệ: $1"; exit 1 ;;
    esac
  done

  if [[ "${use_tmux}" == "true" ]]; then
    local filtered=()
    for a in "${orig_args[@]}"; do [[ "${a}" != "--tmux" ]] && filtered+=("${a}"); done
    launch_in_tmux "real" "${dom}" "${filtered[@]}"
    return
  fi

  case "${ablation}" in
    "") ;;
    mppi)    mode="mppi" ;;
    ilos|ilos_vs) mode="ilos_mrpp" ;;
    *) echo "[LỖI] --ablation '${ablation}' phải là một trong: mppi, ilos, ilos_vs"; exit 1 ;;
  esac

  source_ros
  setup_dds_env "0" "${dom}" "false"

  local hm_resolved=""
  if [[ -n "${heatmap_arg}" || "${fresh_hm}" == "true" ]]; then
    hm_resolved="$(resolve_heatmap_path "${heatmap_arg}")"
    [[ "${fresh_hm}" == "true" ]] && backup_fresh_heatmap "${hm_resolved}"
  fi

  local base_nav_yaml
  base_nav_yaml="$(ros2 pkg prefix usv_navigation)/share/usv_navigation/config/nav2_params.yaml"
  local tmp_yaml="/tmp/usv_override_params_$$.yaml"
  build_override_params_yaml "${base_nav_yaml}" "${tmp_yaml}" \
    "${bounds}" "${gps_box}" "${sweep}" "${cell_size}" "${phase2}" "${hm_resolved}" "${ablation}"

  _USV_AI_PID=""
  _USV_NAV_PID=""
  _USV_BAG_PID=""
  _USV_WD_PID=""
  _USV_REAL_TMP_YAML="${tmp_yaml}"
  _USV_REAL_CLEANED=0
  cleanup_real() {
    [[ "${_USV_REAL_CLEANED:-0}" -eq 1 ]] && return
    _USV_REAL_CLEANED=1
    echo ""
    echo "[USV] Đang dừng an toàn, DISARM và trả K1 về tay cầm RC..."
    _usv_ctl_action "stop" >/dev/null 2>&1 || true
    [[ -n "${_USV_WD_PID:-}" ]] && kill -TERM "${_USV_WD_PID}" 2>/dev/null || true
    [[ -n "${_USV_BAG_PID:-}" ]] && kill -TERM "${_USV_BAG_PID}" 2>/dev/null || true
    [[ -n "${_USV_AI_PID:-}" ]] && kill -TERM "${_USV_AI_PID}" 2>/dev/null || true
    [[ -n "${_USV_NAV_PID:-}" ]] && kill -TERM "${_USV_NAV_PID}" 2>/dev/null || true
    for _ in 1 2 3; do
      local alive=0
      for p in "${_USV_WD_PID:-}" "${_USV_BAG_PID:-}" "${_USV_AI_PID:-}" "${_USV_NAV_PID:-}"; do
        [[ -n "${p}" ]] && kill -0 "${p}" 2>/dev/null && alive=1
      done
      [[ "${alive}" -eq 0 ]] && break
      sleep 1
    done
    for p in "${_USV_WD_PID:-}" "${_USV_BAG_PID:-}" "${_USV_AI_PID:-}" "${_USV_NAV_PID:-}"; do
      [[ -n "${p}" ]] && kill -KILL "${p}" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    rm -f "${_USV_REAL_TMP_YAML:-}" 2>/dev/null || true
  }
  trap cleanup_real INT TERM EXIT

  _USV_BAG_PID="$(start_bag_recorder "${bag_mode}" "${bag_label}")"

  if [[ "${with_ai}" == "true" ]]; then
    if [[ -f "${AI_SCRIPT}" && -x "${AI_PYTHON}" ]]; then
      if [[ -f "${AI_PREVIEW_LAUNCHER}" && "${ai_web_port}" != "0" ]]; then
        echo "[USV] Khởi động Camera AI + Web Preview MJPEG :${ai_web_port} (${AI_SCRIPT} --source ${ai_source})..."
        (
          exec "${AI_PYTHON}" "${AI_PREVIEW_LAUNCHER}" \
            --ai-script "${AI_SCRIPT}" \
            --web-port "${ai_web_port}" \
            -- --source "${ai_source}" --rate-hz "${ai_rate_hz}"
        ) &
      else
        echo "[USV] Khởi động Camera AI (${AI_SCRIPT} --source ${ai_source} --rate-hz ${ai_rate_hz})..."
        (
          cd "${AI_DIR}" || true
          exec "${AI_PYTHON}" "${AI_SCRIPT}" --source "${ai_source}" --rate-hz "${ai_rate_hz}"
        ) &
      fi
      _USV_AI_PID=$!
    else
      echo "[CẢNH BÁO] Không tìm thấy ${AI_SCRIPT} hoặc ${AI_PYTHON} -> bỏ qua Camera AI."
    fi
  fi

  if [[ -n "${wifi_ip}" ]]; then
    echo "[WIFI-WATCHDOG] Đang canh kết nối tới trạm bờ ${wifi_ip} (mất > 3s tự động trả K1 về RC)..."
    (
      misses=0
      tripped=0
      while true; do
        if ping -c 1 -W 1 "${wifi_ip}" >/dev/null 2>&1; then
          if [[ "${tripped}" -eq 1 ]]; then
            echo "[WIFI-WATCHDOG] Đã thấy lại kết nối ${wifi_ip} (thuyền vẫn giữ ở RC an toàn, chạy 'start' nếu muốn tự hành tiếp)."
            tripped=0
          fi
          misses=0
        else
          misses=$((misses + 1))
          if [[ "${misses}" -ge 3 && "${tripped}" -eq 0 ]]; then
            echo "[WIFI-WATCHDOG] MẤT PING TỚI ${wifi_ip} >= 3 GIÂY -> NGẮT TỰ HÀNH & TRẢ K1 VỀ TAY CẦM RC!"
            "${SCRIPT_PATH}" rc --domain "${ROS_DOMAIN_ID}" || true
            tripped=1
          fi
        fi
        sleep 1
      done
    ) &
    _USV_WD_PID=$!
  fi

  echo "[USV] DOMAIN=${ROS_DOMAIN_ID} | Khởi động stack điều hướng (${mode}, port=${port}@${baud}, dry_run=${dry_run}, gps=${gps}, map=${gps_map}, trip_log=${trip_log})..."
  if [[ "${gps_map}" == "true" ]]; then
    local my_ip
    my_ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
    echo "[GPS MAP]    Bảng điều khiển & Camera AI: http://${my_ip:-localhost}:8088"
    if [[ "${with_ai}" == "true" && "${ai_web_port}" != "0" ]]; then
      echo "[CAM STREAM] Luồng Camera AI trực tiếp  : http://${my_ip:-localhost}:${ai_web_port}/ (on-demand: 0% CPU khi tắt)"
    fi
  fi
  ros2 launch usv_navigation usv_stm32_real.launch.py \
    "stm32_port:=${port}" \
    "stm32_baud:=${baud}" \
    "force_dry_run:=${dry_run}" \
    "enable_gps:=${gps}" \
    "enable_usb_gps:=${usb_gps}" \
    "gps_port:=${gps_port}" \
    "gps_baud:=${gps_baud}" \
    "gps_dry_run:=${gps_dry}" \
    "enable_gps_map:=${gps_map}" \
    "enable_trip_logger:=${trip_log}" \
    "controller_mode:=${mode}" \
    "params_file:=${tmp_yaml}" &
  _USV_NAV_PID=$!

  if [[ "${auto_arm}" == "true" ]]; then
    echo "[USV] Đợi /usv/set_arm sẵn sàng rồi tự động ARM + bật tự hành..."
    for _ in $(seq 1 30); do
      if ros2 service list 2>/dev/null | grep -q "^/usv/set_arm$"; then
        sleep 2
        cmd_start --domain "${ROS_DOMAIN_ID}"
        break
      fi
      sleep 1
    done
  else
    echo "[USV] Đang ở trạng thái DISARM an toàn. Mở terminal khác để điều khiển:"
    echo "      Bật tự hành : ${SCRIPT_PATH} start"
    echo "      Lái tay RC  : ${SCRIPT_PATH} rc"
    echo "      Phanh khẩn  : ${SCRIPT_PATH} estop"
    echo "      Xem HUD     : ${SCRIPT_PATH} status --watch"
  fi

  wait "${_USV_NAV_PID}"
}

cmd_data() {
  local sub="${1:-status}"
  local base="${HOME}/usv_data"
  mkdir -p "${base}/trips" "${base}/bags" "${base}/heatmap"
  case "${sub}" in
    status|ls|"")
      echo "=== DUNG LƯỢNG THẺ SD / Ổ ĐĨA ==="
      df -h "${HOME}"
      echo ""
      echo "=== THƯ MỤC DỮ LIỆU: ${base} ==="
      du -sh "${base}/trips" "${base}/bags" "${base}/heatmap" 2>/dev/null || true
      echo ""
      echo "--- Trips mới nhất ---"
      ls -lht "${base}/trips" 2>/dev/null | head -n 6 || true
      echo "--- Bags mới nhất ---"
      ls -lht "${base}/bags" 2>/dev/null | head -n 6 || true
      echo "--- Heatmap ---"
      ls -lht "${base}/heatmap" 2>/dev/null | head -n 6 || true
      ;;
    migrate)
      echo "[DATA] Di chuyển dữ liệu cũ vào ${base}/ (không ghi đè)..."
      if [[ -d "${HOME}/usv_logs" ]]; then
        mv -n "${HOME}/usv_logs/"* "${base}/trips/" 2>/dev/null || true
      fi
      if [[ -d "${HOME}/ros2_ws/bags" ]]; then
        mv -n "${HOME}/ros2_ws/bags/"* "${base}/bags/" 2>/dev/null || true
      fi
      if [[ -f "${HOME}/.ros/usv_trash_heatmap.json" ]]; then
        mv -n "${HOME}/.ros/usv_trash_heatmap.json" "${base}/heatmap/" 2>/dev/null || true
      fi
      echo "[DATA] Hoàn tất. Kiểm tra lại bằng: usv data"
      ;;
    backup)
      local my_ip
      my_ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
      echo "[DATA] Trên laptop, chạy lệnh sau để sao lưu toàn bộ dữ liệu từ Pi 5:"
      echo "  scp -r ${USER}@${my_ip:-192.168.100.11}:~/usv_data ."
      ;;
    *)
      echo "Dùng: usv data [status|migrate|backup]"
      return 1
      ;;
  esac
}

cmd_test() {
  echo "[TEST] Dọn sạch tiến trình cũ trước khi chạy tự kiểm thử phần cứng..."
  cmd_clean >/dev/null 2>&1 || true
  python3 "${WS_DIR}/scripts/usv_self_test.py" "$@"
}

print_help() {
  cat <<EOF
================================================================================
 TRÌNH ĐIỀU KHIỂN TỰ HÀNH USV — HƯỚNG DẪN NHANH
================================================================================
1. LỆNH CHÍNH:
  ./scripts/run_usv_auto.sh real [tùy chọn]     Khởi động thuyền thật (Pi 5 + STM32)
  ./scripts/run_usv_auto.sh sim  [tùy chọn]     Khởi động mô phỏng Gazebo Harmonic
  ./scripts/run_usv_auto.sh start               Đóng K1 -> Auto + ARM + bật tự hành
  ./scripts/run_usv_auto.sh rc                  Trả lái về tay cầm RC (giữ AI & Bag)
  ./scripts/run_usv_auto.sh estop               Phanh khẩn cấp (<20ms, chốt khóa cứng)
  ./scripts/run_usv_auto.sh stop                Dừng tự hành, DISARM & nhả K1 về RC
  ./scripts/run_usv_auto.sh status [--watch]    Bảng HUD giám sát trực tiếp trên SSH
  ./scripts/run_usv_auto.sh rviz   [--sim]      Mở trạm mặt đất RViz2 trên Laptop
  ./scripts/run_usv_auto.sh map    [--dry-run]  Mở bản đồ web GPS trực quan (:8088)
  ./scripts/run_usv_auto.sh data   [status|migrate|backup] Quản lý dữ liệu ~/usv_data/
  ./scripts/run_usv_auto.sh test   [--with-motors|--skip-ai] Tự kiểm thử 7 hạng mục & tự tắt
  ./scripts/run_usv_auto.sh tune-cam [--total-minutes 20]    Kiểm thử & tự chỉnh Camera AI (khóa động cơ)
  ./scripts/run_usv_auto.sh attach              Vào lại màn hình tmux sau khi rớt SSH
  ./scripts/run_usv_auto.sh clean               Dọn sạch mọi tiến trình treo (Gazebo/ROS/Nav2/AI)

2. TÙY CHỌN NHÓM 2 (VÙNG NHIỆM VỤ, PHA 1/2 & BẢN ĐỒ NHIỆT — dùng cho cả real & sim):
  --bounds x0,x1,y0,y1        Khoanh vùng quét theo mét (vd: --bounds 0,12,-3,3)
  --gps-box lat0,lon0,lat1,lon1  Khoanh vùng bằng 2 góc GPS (tự bật enable_gps:=true)
  --sweep <x|y>               Hướng cày Boustrophedon dọc trục x hoặc y
  --cell-size <m>             Kích thước ô lưới C* (mặc định 0.90)
  --phase2                    Bỏ qua Pha 1 C*, tuần tra thẳng điểm nóng IACO Stage 1
  --heatmap <tên.json>        Chọn file bản đồ nhiệt riêng cho từng hồ/kênh
  --fresh-heatmap             Sao lưu heatmap cũ sang .bak và học lại từ đầu

3. TÙY CHỌN NHÓM 4 (CHỐNG MẤT KẾT NỐI WI-FI / SSH TRÊN HỒ):
  --tmux                      Chạy trong phiên tmux 3 khung (rớt SSH thuyền vẫn chạy)
  --wifi-watchdog <IP_laptop> Mất ping tới laptop >= 3s tự động trả K1 về tay cầm RC

4. TÙY CHỌN NHÓM 5 (MẠNG DDS & CÁCH LY MÔ PHỎNG):
  --domain <id>               Đổi ROS_DOMAIN_ID (mặc định: real=0 SUBNET, sim=10 LOCALHOST)
  --lan                       Cho phép sim phát DDS ra mạng LAN (mặc định khóa LOCALHOST)

5. TÙY CHỌN NHÓM 6 (THỰC NGHIỆM ĐATN, GHI ROSBAG, RTF & CAMERA AI):
  --ablation <mppi|ilos|ilos_vs>  Chạy cấu hình đối chứng chuẩn cho báo cáo ĐATN
  --bag [nhãn]                Ghi ros2 bag gọn nhẹ (18 topic cốt lõi)
  --bag-full [nhãn]           Ghi ros2 bag đầy đủ 3D (26 topic để phát lại RViz2)
  --rtf <hệ_số>               Tốc độ thời gian thực Gazebo cho sim (vd: --rtf 1.0, 2.0, 4.0)
  --ai-source <picam|usb|mp4> Nguồn hình cho usv_ai_node.py (mặc định: picam)
  --ai-rate-hz <hz>           Tần số chụp Pi Camera (mặc định: 8.0)
  --ai-web-port <port>        Cổng MJPEG Camera AI Live (mặc định: 8089, 0 để tắt)
  --no-ai-preview             Tắt máy chủ MJPEG Camera AI (:8089)
  --port <dev> --baud <bps>   Cổng UART STM32 (mặc định: /dev/ttyAMA0 @ 921600)
  --dry-run | --no-ai | --gps | --gps-port <dev> | --gps-baud <bps> | --gps-dry-run | --map | --no-map | --no-trip-log | --arm
================================================================================
EOF
}

cmd_web_info() {
  local my_ip
  my_ip="$(hostname -I 2>/dev/null | awk '{print $1}')"
  my_ip="${my_ip:-localhost}"
  echo "================================================================================"
  echo "  GIAO DIỆN WEB ĐIỀU KHIỂN & CAMERA AI TRỰC TIẾP (Mở trên laptop / điện thoại)"
  echo "================================================================================"
  echo "  1) Bảng điều khiển + Bản đồ GPS + Nút bật Camera AI : http://${my_ip}:8088"
  echo "  2) Luồng Camera AI toàn màn hình (MJPEG on-demand)  : http://${my_ip}:8089/"
  echo "  3) Chụp ảnh Camera AI hiện tại (có box + đường bờ)  : http://${my_ip}:8089/snapshot.jpg"
  echo "--------------------------------------------------------------------------------"
  if curl -fsS --max-time 1 "http://127.0.0.1:8088/api/state" >/dev/null 2>&1; then
    echo "  [OK]   Cổng 8088 (Dashboard & Bản đồ GPS) đang hoạt động."
  else
    echo "  [OFF]  Cổng 8088 chưa chạy (hãy khởi chạy mục 1, 2 hoặc 3 trước)."
  fi
  if curl -fsS --max-time 1 "http://127.0.0.1:8089/status" >/dev/null 2>&1; then
    echo "  [OK]   Cổng 8089 (Camera AI Live MJPEG) đang hoạt động (0% CPU khi tắt xem)."
  else
    echo "  [OFF]  Cổng 8089 chưa chạy (chỉ bật khi chạy real có Camera AI)."
  fi
  echo "================================================================================"
}

cmd_menu() {
  while true; do
    cat <<'MENU'

================================================================================
   MENU ĐIỀU KHIỂN USV TỰ HÀNH  (gõ số để chọn — 0 để thoát)
================================================================================
  [THUYỀN THẬT — PI 5 + STM32F407]
   1) real --tmux          Chạy nền 3 khung + Web :8088 + Camera AI Live :8089
   2) Hạ thủy ghi báo cáo  Chạy dưới nước (--tmux + --gps + --wifi-watchdog + --bag-full)
   3) real --dry-run       Test khô không mở UART /dev/ttyAMA0 (chạy thử logic + AI)

  [ĐIỀU KHIỂN QUYỀN LÁI & AN TOÀN]
   4) start                Đóng K1 -> Auto + ARM + bật tự hành
   5) rc                   Trả lái tay FlySky RC (giữ AI, EKF & Rosbag)
   6) estop                Phanh khẩn cấp (<20ms, chốt khóa cứng + trả RC)
   7) stop                 Dừng tự hành, DISARM & nhả K1 về RC

  [GIÁM SÁT, WEB CAMERA AI & TRẠM MẶT ĐẤT]
   8) status --watch       Bảng HUD trực tiếp trên SSH (không cần GUI)
   9) web                  Xem link & kiểm tra Web :8088 + Camera AI Live :8089
  10) rviz                 Mở RViz2 trạm bờ xem trực tiếp thuyền thật qua Wi-Fi
  11) attach               Vào lại màn hình tmux sau khi rớt SSH

  [MÔ PHỎNG GAZEBO & THỰC NGHIỆM ĐATN]
  12) sim                  Mở Gazebo + RViz2 (ILOS + MRPP, cách ly DOMAIN=10)
  13) sim headless         Chạy nhanh không GUI + ghi ros2 bag đầy đủ (--bag-full)
  14) ablation             Chạy thực nghiệm đối chứng (mppi / ilos / ilos_vs)

  [KIỂM THỬ, TINH CHỈNH & TIỆN ÍCH]
  15) test                 Tự động kiểm thử 7 hạng mục phần cứng/AI rồi tự tắt sạch
  16) tune-cam             Kiểm thử bền bỉ & tự chỉnh Camera AI (khóa động cơ 100%)
  17) data                 Xem dung lượng SD & dữ liệu ~/usv_data/{trips,bags,heatmap,cam_tune}
  18) clean                Dọn sạch mọi tiến trình Gazebo / ROS 2 / Nav2 / AI / tmux treo
  19) help                 Xem toàn bộ cờ nâng cao (--bounds, --gps-box, --ai-rate-hz...)
   0) Thoát
================================================================================
MENU
    read -r -p "Chọn số [0-19]: " choice || return 0
    case "${choice}" in
      1)
        read -r -p "Vùng quét mét x0,x1,y0,y1 hoặc WxH (Enter để mặc định, vd: 0,10,-5,5 hoặc 10x10): " bnd || true
        read -r -p "Bật GPS ngoài trời? [y/N]: " gflag || true
        read -r -p "Ghi rosbag đầy đủ? (nhập nhãn vd: ho1, Enter để bỏ qua): " blabel || true
        read -r -p "Cờ thêm (Enter để mặc định, vd: --phase2 --sweep x): " extra || true
        bnd="${bnd#"${bnd%%[![:space:]]*}"}"; bnd="${bnd%"${bnd##*[![:space:]]}"}"
        gflag="${gflag#"${gflag%%[![:space:]]*}"}"; gflag="${gflag%"${gflag##*[![:space:]]}"}"
        blabel="${blabel#"${blabel%%[![:space:]]*}"}"; blabel="${blabel%"${blabel##*[![:space:]]}"}"
        local m1_args=(--tmux)
        [[ -n "${bnd}" ]] && m1_args+=(--bounds "${bnd}")
        [[ "${gflag}" == "y" || "${gflag}" == "Y" ]] && m1_args+=(--gps)
        [[ -n "${blabel}" ]] && m1_args+=(--bag-full "${blabel}")
        # shellcheck disable=SC2086
        cmd_real "${m1_args[@]}" ${extra:-} || true
        ;;
      2)
        read -r -p "IP laptop trên bờ cho Wi-Fi Watchdog (vd: 192.168.100.6, Enter để tắt): " lip || true
        read -r -p "Bật GPS ngoài trời (--gps)? [Y/n]: " gflag || true
        read -r -p "Khoanh vùng (vd: 0,10,-5,5 hoặc 10x10, Enter để mặc định): " bnd || true
        read -r -p "Nhãn ghi ros2 bag 26 topic (Enter = wet_test): " blabel || true
        lip="${lip#"${lip%%[![:space:]]*}"}"; lip="${lip%"${lip##*[![:space:]]}"}"
        gflag="${gflag#"${gflag%%[![:space:]]*}"}"; gflag="${gflag%"${gflag##*[![:space:]]}"}"
        bnd="${bnd#"${bnd%%[![:space:]]*}"}"; bnd="${bnd%"${bnd##*[![:space:]]}"}"
        blabel="${blabel#"${blabel%%[![:space:]]*}"}"; blabel="${blabel%"${blabel##*[![:space:]]}"}"
        local m2_args=(--tmux --bag-full "${blabel:-wet_test}")
        [[ "${gflag}" != "n" && "${gflag}" != "N" ]] && m2_args+=(--gps)
        [[ -n "${lip}" ]] && m2_args+=(--wifi-watchdog "${lip}")
        [[ -n "${bnd}" ]] && m2_args+=(--bounds "${bnd}")
        cmd_real "${m2_args[@]}" || true
        ;;
      3)
        read -r -p "Cờ thêm (Enter để mặc định, vd: --no-ai --bounds 0,12,-3,3): " extra || true
        # shellcheck disable=SC2086
        cmd_real --dry-run ${extra:-} || true
        ;;
      4) cmd_start || true ;;
      5) cmd_rc || true ;;
      6) cmd_estop || true ;;
      7) cmd_stop || true ;;
      8)
        read -r -p "Xem mô phỏng? (Enter = thuyền thật, gõ 's' = sim): " sflag || true
        if [[ "${sflag}" == "s" || "${sflag}" == "S" ]]; then
          cmd_status --sim --watch || true
        else
          cmd_status --watch || true
        fi
        ;;
      9) cmd_web_info || true ;;
      10) cmd_rviz || true ;;
      11) cmd_attach || true ;;
      12)
        read -r -p "Cờ thêm (Enter để mặc định, vd: mppi hoặc --rtf 2.0): " extra || true
        # shellcheck disable=SC2086
        cmd_sim ${extra:-} || true
        ;;
      13)
        read -r -p "Nhãn ros2 bag (Enter = sim_exp): " blabel || true
        read -r -p "Hệ số tốc độ RTF (Enter = 2.0): " brtf || true
        cmd_sim headless --rtf "${brtf:-2.0}" --bag-full "${blabel:-sim_exp}" || true
        ;;
      14)
        read -r -p "Chọn bộ đối chứng [mppi / ilos / ilos_vs] (Enter = ilos_vs): " abl || true
        abl="${abl:-ilos_vs}"
        cmd_sim headless --rtf 2.0 --ablation "${abl}" --bag-full "exp_${abl}" || true
        ;;
      15)
        read -r -p "Quay thử động cơ 1.5s/bên? [y/N]: " mflag || true
        if [[ "${mflag}" == "y" || "${mflag}" == "Y" ]]; then
          cmd_test --with-motors || true
        else
          cmd_test || true
        fi
        ;;
      16)
        read -r -p "Tổng thời gian kiểm thử (phút, Enter = 5, tối đa 20): " tmin || true
        read -r -p "Thời lượng mỗi vòng đo (giây, Enter = 120): " rsec || true
        source_ros
        setup_dds_env "0" "" "false"
        python3 "${WS_DIR}/scripts/usv_camera_soak_autotune.py" \
          --total-minutes "${tmin:-5}" --round-seconds "${rsec:-120}" || true
        ;;
      17)
        read -r -p "Thao tác [status / migrate / backup] (Enter = status): " dsub || true
        cmd_data "${dsub:-status}" || true
        ;;
      18) cmd_clean || true ;;
      19) print_help || true ;;
      0|q|Q|exit) echo "[USV] Thoát menu."; return 0 ;;
      *) echo "[LỖI] Lựa chọn '${choice}' không hợp lệ (nhập 0..19)." ;;
    esac
  done
}

ACTION="${1:-menu}"
shift || true
case "${ACTION}" in
  menu)   cmd_menu ;;
  sim)    cmd_sim "$@" ;;
  real)   cmd_real "$@" ;;
  start)  cmd_start "$@" ;;
  stop)   cmd_stop "$@" ;;
  estop)  cmd_estop "$@" ;;
  rc)     cmd_rc "$@" ;;
  status)   cmd_status "$@" ;;
  web)      cmd_web_info ;;
  rviz)     cmd_rviz "$@" ;;
  map)    cmd_map "$@" ;;
  data)     cmd_data "$@" ;;
  test)     cmd_test "$@" ;;
  tune-cam)
    source_ros
    setup_dds_env "0" "" "false"
    python3 "${WS_DIR}/scripts/usv_camera_soak_autotune.py" "$@"
    ;;
  attach)   cmd_attach ;;
  clean)  cmd_clean ;;
  help|--help|-h) print_help ;;
  *)
    echo "[LỖI] Lệnh không tồn tại: '${ACTION}'"
    print_help
    exit 1
    ;;
esac
