#!/usr/bin/env bash
# =============================================================================
# Cấu hình Raspberry Pi 5 (Ubuntu Server 24.04) để nối Pixhawk 6C qua UART TELEM2
# và tự khởi động stack USV khi bật nguồn.
#
# Mặc định chỉ IN KẾ HOẠCH (dry-run). Dùng --apply (cần sudo) để thực hiện.
#
#   ./scripts/setup_pi5_pixhawk_link.sh                # xem sẽ làm gì
#   sudo ./scripts/setup_pi5_pixhawk_link.sh --apply   # thực hiện (idempotent)
#   ./scripts/setup_pi5_pixhawk_link.sh --check        # kiểm tra trạng thái hiện tại
#   sudo ./scripts/setup_pi5_pixhawk_link.sh --apply --service   # + cài systemd service
#
# Việc làm:
#   1. /boot/firmware/config.txt : enable_uart=1, dtparam=uart0=on
#   2. /boot/firmware/cmdline.txt: bỏ console=serial0/ttyAMA0 (tránh chèn text vào MAVLink)
#   3. tắt serial-getty@ttyAMA0
#   4. udev: /dev/pixhawk -> ttyAMA0, thêm user vào dialout
#   5. (tuỳ chọn) systemd: usv-stack.service chạy usv_pixhawk_real.launch.py
# Sau khi --apply cần `sudo reboot` để UART có hiệu lực.
# =============================================================================
set -euo pipefail

MODE="plan"
WITH_SERVICE=0
UART_DEV="/dev/ttyAMA0"
BAUD="921600"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG_TXT="${PI_CONFIG_TXT:-/boot/firmware/config.txt}"
CMDLINE_TXT="${PI_CMDLINE_TXT:-/boot/firmware/cmdline.txt}"
UDEV_RULE="${PI_UDEV_RULE:-/etc/udev/rules.d/99-usv-pixhawk.rules}"
SERVICE_FILE="${PI_SERVICE_FILE:-/etc/systemd/system/usv-stack.service}"
TARGET_USER="${SUDO_USER:-${USER:-$(id -un)}}"

usage() { sed -n '2,22p' "$0"; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --apply) MODE="apply" ;;
    --check) MODE="check" ;;
    --service) WITH_SERVICE=1 ;;
    --device) UART_DEV="${2:?--device cần giá trị}"; shift ;;
    --baud) BAUD="${2:?--baud cần giá trị}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Tuỳ chọn không hợp lệ: $1" >&2; usage; exit 2 ;;
  esac
  shift
done

say() { printf '%s\n' "$*"; }
need_root() {
  if [[ "${MODE}" == "apply" && "$(id -u)" -ne 0 ]]; then
    echo "--apply cần quyền root: chạy lại với sudo." >&2
    exit 1
  fi
}

has_line() { grep -qxF "$1" "$2" 2>/dev/null; }

ensure_line() {
  local line="$1" file="$2"
  if has_line "${line}" "${file}"; then
    say "  [giữ nguyên] ${file}: '${line}' đã có"
  elif [[ "${MODE}" == "apply" ]]; then
    printf '%s\n' "${line}" >> "${file}"
    say "  [đã thêm]    ${file}: '${line}'"
  else
    say "  [sẽ thêm]    ${file}: '${line}'"
  fi
}

strip_console_tokens() {
  [[ -f "${CMDLINE_TXT}" ]] || { say "  [bỏ qua] không có ${CMDLINE_TXT}"; return; }
  if grep -qE 'console=(serial0|ttyAMA0),[0-9]+' "${CMDLINE_TXT}"; then
    if [[ "${MODE}" == "apply" ]]; then
      cp -n "${CMDLINE_TXT}" "${CMDLINE_TXT}.usv.bak"
      sed -i -E 's/[[:space:]]*console=(serial0|ttyAMA0),[0-9]+//g' "${CMDLINE_TXT}"
      say "  [đã sửa]     ${CMDLINE_TXT}: bỏ console serial (bản gốc: ${CMDLINE_TXT}.usv.bak)"
    else
      say "  [sẽ sửa]     ${CMDLINE_TXT}: bỏ console=serial0/ttyAMA0"
    fi
  else
    say "  [giữ nguyên] ${CMDLINE_TXT}: không có console trên UART"
  fi
}

do_check() {
  say "== Kiểm tra liên kết Pi 5 <-> Pixhawk =="
  [[ -f "${CONFIG_TXT}" ]] && { has_line "enable_uart=1" "${CONFIG_TXT}" && say "OK   enable_uart=1" || say "MISS enable_uart=1"; \
    has_line "dtparam=uart0=on" "${CONFIG_TXT}" && say "OK   dtparam=uart0=on" || say "MISS dtparam=uart0=on"; } \
    || say "WARN không thấy ${CONFIG_TXT} (không phải Pi?)"
  if [[ -f "${CMDLINE_TXT}" ]] && grep -qE 'console=(serial0|ttyAMA0)' "${CMDLINE_TXT}"; then
    say "MISS cmdline còn console trên UART"
  else
    say "OK   cmdline không chiếm UART"
  fi
  systemctl is-enabled "serial-getty@ttyAMA0.service" 2>/dev/null | grep -q enabled \
    && say "MISS serial-getty@ttyAMA0 đang bật" || say "OK   serial-getty@ttyAMA0 đã tắt"
  [[ -e "${UART_DEV}" ]] && say "OK   ${UART_DEV} tồn tại" || say "MISS ${UART_DEV} chưa có (cần reboot sau --apply)"
  [[ -e /dev/pixhawk ]] && say "OK   /dev/pixhawk -> $(readlink -f /dev/pixhawk)" || say "MISS /dev/pixhawk (udev rule)"
  id -nG "${TARGET_USER}" | tr ' ' '\n' | grep -qx dialout \
    && say "OK   ${TARGET_USER} thuộc dialout" || say "MISS ${TARGET_USER} chưa thuộc dialout"
  [[ -f "${SERVICE_FILE}" ]] && say "OK   ${SERVICE_FILE}" || say "INFO chưa cài systemd service (tuỳ chọn --service)"
}

render_service() {
  cat <<EOF
[Unit]
Description=USV autonomous trash-collector stack (ROS 2 Jazzy + Nav2 + MAVROS)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${TARGET_USER}
Environment=HOME=/home/${TARGET_USER}
ExecStart=/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && source ${WS_DIR}/install/setup.bash && exec ros2 launch usv_navigation usv_pixhawk_real.launch.py fcu_url:=${UART_DEV}:${BAUD} controller_mode:=ilos_mrpp'
Restart=on-failure
RestartSec=5
# Dừng êm: launch nhận SIGINT, bridge tự phát lệnh dừng (0,0) trước khi thoát
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
EOF
}

do_plan_or_apply() {
  need_root
  say "== ${MODE^^}: cấu hình UART ${UART_DEV} @ ${BAUD} =="
  say "1) ${CONFIG_TXT}"
  if [[ -f "${CONFIG_TXT}" ]]; then
    ensure_line "enable_uart=1" "${CONFIG_TXT}"
    ensure_line "dtparam=uart0=on" "${CONFIG_TXT}"
  else
    say "  [bỏ qua] không có ${CONFIG_TXT} (không phải Raspberry Pi?)"
  fi
  say "2) ${CMDLINE_TXT}"
  strip_console_tokens
  say "3) serial-getty@ttyAMA0"
  if [[ "${MODE}" == "apply" ]]; then
    systemctl disable --now serial-getty@ttyAMA0.service >/dev/null 2>&1 || true
    say "  [đã tắt]"
  else
    say "  [sẽ tắt] serial-getty@ttyAMA0.service"
  fi
  say "4) udev + dialout"
  local rule="SUBSYSTEM==\"tty\", KERNEL==\"$(basename "${UART_DEV}")\", SYMLINK+=\"pixhawk\", GROUP=\"dialout\", MODE=\"0660\""
  if [[ "${MODE}" == "apply" ]]; then
    printf '%s\n' "${rule}" > "${UDEV_RULE}"
    udevadm control --reload-rules 2>/dev/null || true
    usermod -aG dialout "${TARGET_USER}"
    say "  [đã ghi] ${UDEV_RULE}; user ${TARGET_USER} đã thêm vào dialout"
  else
    say "  [sẽ ghi] ${UDEV_RULE}: ${rule}"
    say "  [sẽ chạy] usermod -aG dialout ${TARGET_USER}"
  fi
  if [[ "${WITH_SERVICE}" -eq 1 ]]; then
    say "5) systemd ${SERVICE_FILE}"
    if [[ "${MODE}" == "apply" ]]; then
      render_service > "${SERVICE_FILE}"
      systemctl daemon-reload
      systemctl enable usv-stack.service
      say "  [đã cài & enable] (chạy ngay: sudo systemctl start usv-stack)"
    else
      say "  [sẽ ghi] nội dung:"
      render_service | sed 's/^/    | /'
    fi
  fi
  [[ "${MODE}" == "apply" ]] && say $'\nXong. Hãy chạy: sudo reboot  (UART mới có hiệu lực)'
  say $'\nBước kế tiếp sau reboot:'
  say "  ./scripts/setup_mavlink_pixhawk.sh --probe ${UART_DEV} --baud ${BAUD}"
  say "  python3 -m usv_navigation.pixhawk_params --device ${UART_DEV} --baud ${BAUD} \\"
  say "      --parm ${WS_DIR}/src/usv_navigation/config/ardurover_usv.parm"
}

case "${MODE}" in
  check) do_check ;;
  plan|apply) do_plan_or_apply ;;
esac
