#!/usr/bin/env bash
# ==============================================================================
# MAVLink & MAVROS Setup / Diagnostic Tool for Pixhawk 6C (ArduRover GUIDED)
# Project : USV Autonomous Trash-Collection (0.55 x 0.32 x 0.20 m, 2.65 kg)
# Target  : ROS 2 Jazzy on Ubuntu 24.04 (WSL2 usbipd-win & Raspberry Pi 5 UART)
#
# Modes:
#   ./scripts/setup_mavlink_pixhawk.sh --check
#   ./scripts/setup_mavlink_pixhawk.sh --check --probe /dev/ttyACM0 --baud 921600
#   ./scripts/setup_mavlink_pixhawk.sh --probe /dev/ttyAMA0 --baud 921600
#   ./scripts/setup_mavlink_pixhawk.sh --install
# ==============================================================================
set -euo pipefail

ROS_DISTRO_TARGET="jazzy"
ROS_SETUP="/opt/ros/${ROS_DISTRO_TARGET}/setup.bash"
MAVROS_GEOLIB_INSTALLER="/opt/ros/${ROS_DISTRO_TARGET}/lib/mavros/install_geographiclib_datasets.sh"
GEOLIB_DIR="/usr/share/GeographicLib"

MODE=""
PROBE_DEV=""
PROBE_BAUD="921600"
PROBE_TIMEOUT="8"
STRICT_CHECK=0

# Formatting colors (auto-disabled if stdout is not a terminal)
if [[ -t 1 ]]; then
  C_GREEN="\033[0;32m"
  C_YELLOW="\033[1;33m"
  C_RED="\033[0;31m"
  C_CYAN="\033[0;36m"
  C_BOLD="\033[1m"
  C_RESET="\033[0m"
else
  C_GREEN=""
  C_YELLOW=""
  C_RED=""
  C_CYAN=""
  C_BOLD=""
  C_RESET=""
fi

ok()   { printf "${C_GREEN}[  OK  ]${C_RESET} %s\n" "$*"; }
warn() { printf "${C_YELLOW}[ WARN ]${C_RESET} %s\n" "$*"; }
miss() { printf "${C_RED}[MISS! ]${C_RESET} %s\n" "$*"; }
info() { printf "${C_CYAN}[ INFO ]${C_RESET} %s\n" "$*"; }

usage() {
  cat <<'EOF'
Usage:
  ./scripts/setup_mavlink_pixhawk.sh [OPTIONS]

Options:
  --check                 Run non-root diagnostics (ROS 2 Jazzy, MAVROS packages,
                          GeographicLib datasets, pymavlink, dialout group, and
                          serial devices /dev/ttyACM*, /dev/ttyAMA*, /dev/ttyUSB*).
  --install               Idempotently install ros-jazzy-mavros, ros-jazzy-mavros-extras,
                          ros-jazzy-mavros-msgs, pymavlink, GeographicLib datasets
                          (geoids/gravity/magnetic), and add current user to dialout.
  --probe <DEVICE>        Perform a quick pymavlink MAVLink HEARTBEAT probe on <DEVICE>
                          (e.g., /dev/ttyACM0 on WSL2 or /dev/ttyAMA0 on Raspberry Pi 5).
  --baud <BAUDRATE>       Serial baud rate for --probe (default: 921600).
  --timeout <SECONDS>     Heartbeat wait timeout for --probe (default: 8).
  --strict                Return non-zero exit code in --check if any dependency is missing.
  -h, --help              Show this help message.

Examples:
  ./scripts/setup_mavlink_pixhawk.sh --check
  ./scripts/setup_mavlink_pixhawk.sh --install
  ./scripts/setup_mavlink_pixhawk.sh --probe /dev/ttyACM0 --baud 921600
  ./scripts/setup_mavlink_pixhawk.sh --check --probe /dev/ttyAMA0 --baud 921600
EOF
}

resolve_target_user() {
  if [[ -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
    printf "%s" "${SUDO_USER}"
  elif [[ -n "${USER:-}" ]]; then
    printf "%s" "${USER}"
  else
    id -un
  fi
}

detect_platform() {
  if grep -qiE "microsoft|wsl" /proc/version 2>/dev/null; then
    printf "WSL2"
  elif [[ -f /proc/device-tree/model ]] && tr -d '\0' </proc/device-tree/model | grep -qi "Raspberry Pi"; then
    tr -d '\0' </proc/device-tree/model
  else
    printf "Linux (%s)" "$(uname -m)"
  fi
}

is_dpkg_installed() {
  local pkg="$1"
  local status
  status="$(dpkg-query -W -f='${Status}' "${pkg}" 2>/dev/null || true)"
  [[ "${status}" == "install ok installed" ]]
}

has_nonempty_dir() {
  local dir="$1"
  [[ -d "${dir}" ]] && [[ -n "$(ls -A "${dir}" 2>/dev/null || true)" ]]
}

has_pymavlink() {
  python3 -c "import pymavlink" >/dev/null 2>&1
}

run_probe() {
  local dev="$1"
  local baud="$2"
  local timeout_sec="$3"

  printf "\n${C_BOLD}=== MAVLink Heartbeat Probe (${dev} @ ${baud} baud) ===${C_RESET}\n"

  if [[ ! -e "${dev}" ]]; then
    miss "Serial device '${dev}' does not exist."
    local platform
    platform="$(detect_platform)"
    if [[ "${platform}" == "WSL2" ]]; then
      info "On Windows PowerShell (Admin), attach Pixhawk 6C via usbipd-win:"
      info "  usbipd list"
      info "  usbipd bind --busid <BUSID>"
      info "  usbipd attach --wsl --busid <BUSID>"
    else
      info "Check physical USB / TELEM2 UART wiring and verify /dev/ttyACM0, /dev/ttyAMA0, or /dev/ttyUSB0."
    fi
    return 1
  fi

  if [[ ! -r "${dev}" || ! -w "${dev}" ]]; then
    warn "Current shell lacks read/write permission on '${dev}': $(ls -l "${dev}")"
    warn "Ensure your user is in 'dialout' (run --install, then 'newgrp dialout' or re-login)."
  fi

  if ! has_pymavlink; then
    miss "Python module 'pymavlink' is not installed; cannot decode MAVLink HEARTBEAT."
    info "Install it first with: ./scripts/setup_mavlink_pixhawk.sh --install"
    return 1
  fi

  python3 - "${dev}" "${baud}" "${timeout_sec}" <<'PYEOF'
import sys
import time
from pymavlink import mavutil

device = sys.argv[1]
baud = int(sys.argv[2])
timeout_sec = float(sys.argv[3])

print(f"[ INFO ] Opening MAVLink connection on {device} (baud={baud}, timeout={timeout_sec:.1f}s)...")
conn = mavutil.mavlink_connection(device, baud=baud, source_system=255)

# Send a GCS heartbeat to wake MAVLink2 ports if silent
try:
    conn.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        0,
    )
except Exception:
    pass

deadline = time.monotonic() + timeout_sec
hb = None
while time.monotonic() < deadline:
    remaining = max(0.1, deadline - time.monotonic())
    msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=min(1.0, remaining))
    if msg is None:
        continue
    if msg.get_srcSystem() == 255 or msg.type == mavutil.mavlink.MAV_TYPE_GCS:
        continue
    hb = msg
    break

if hb is None:
    print(f"[MISS! ] No FCU HEARTBEAT received on {device} within {timeout_sec:.1f}s.")
    print("         Verify SERIAL2_PROTOCOL=2 (MAVLink2), SERIAL2_BAUD=921 (921600), and TX/RX crossover.")
    sys.exit(2)

sys_id = hb.get_srcSystem()
comp_id = hb.get_srcComponent()
mode_str = mavutil.mode_string_v10(hb)
armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
mav_ver = "v2.0" if getattr(conn, "mavlink20", lambda: False)() else "v1.0"
autopilot_map = {
    mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA: "ArduPilot",
    mavutil.mavlink.MAV_AUTOPILOT_PX4: "PX4",
}
vehicle_map = {
    mavutil.mavlink.MAV_TYPE_SURFACE_BOAT: "Surface Boat (FRAME_CLASS=2)",
    mavutil.mavlink.MAV_TYPE_GROUND_ROVER: "Ground Rover (FRAME_CLASS=1)",
}
ap_name = autopilot_map.get(hb.autopilot, f"ID={hb.autopilot}")
veh_name = vehicle_map.get(hb.type, f"MAV_TYPE={hb.type}")

print(
    f"[  OK  ] HEARTBEAT received! sys_id={sys_id}, comp_id={comp_id}, "
    f"protocol={mav_ver}, autopilot={ap_name}, type={veh_name}, "
    f"mode={mode_str}, armed={'ARMED' if armed else 'DISARMED'}"
)
sys.exit(0)
PYEOF
}

run_check() {
  local missing_count=0
  local target_user
  local platform
  target_user="$(resolve_target_user)"
  platform="$(detect_platform)"

  printf "${C_BOLD}======================================================================${C_RESET}\n"
  printf "${C_BOLD} USV Pixhawk 6C MAVLink / MAVROS Environment Check (ROS 2 Jazzy)      ${C_RESET}\n"
  printf "${C_BOLD}======================================================================${C_RESET}\n"
  info "Platform    : ${platform}"
  info "Kernel      : $(uname -sr)"
  info "Target User : ${target_user}"

  # 1. ROS 2 Jazzy base
  printf "\n${C_BOLD}[1/5] ROS 2 Jazzy & MAVROS Packages${C_RESET}\n"
  if [[ -f "${ROS_SETUP}" ]]; then
    ok "ROS 2 Jazzy found (${ROS_SETUP})"
  else
    miss "ROS 2 Jazzy not found at ${ROS_SETUP} (note: if running inside a restricted container/sandbox, /opt may be hidden)"
    missing_count=$((missing_count + 1))
  fi

  local apt_pkgs=(
    "ros-jazzy-mavros"
    "ros-jazzy-mavros-extras"
    "ros-jazzy-mavros-msgs"
    "geographiclib-tools"
    "python3-serial"
  )
  local pkg
  for pkg in "${apt_pkgs[@]}"; do
    if is_dpkg_installed "${pkg}"; then
      local ver
      ver="$(dpkg-query -W -f='${Version}' "${pkg}" 2>/dev/null || echo "installed")"
      ok "Package '${pkg}' installed (${ver})"
    else
      miss "Package '${pkg}' is NOT installed"
      missing_count=$((missing_count + 1))
    fi
  done

  # 2. pymavlink
  printf "\n${C_BOLD}[2/5] Python MAVLink Tooling (pymavlink)${C_RESET}\n"
  if has_pymavlink; then
    local pymav_ver
    pymav_ver="$(python3 -c 'import pymavlink; print(getattr(pymavlink, "__version__", "installed"))' 2>/dev/null || echo "installed")"
    ok "Python 'pymavlink' importable (version: ${pymav_ver})"
  elif is_dpkg_installed "python3-pymavlink"; then
    ok "APT package 'python3-pymavlink' installed"
  else
    miss "Python 'pymavlink' is NOT installed"
    missing_count=$((missing_count + 1))
  fi

  # 3. GeographicLib datasets (mandatory for MAVROS startup)
  printf "\n${C_BOLD}[3/5] GeographicLib Datasets (${GEOLIB_DIR})${C_RESET}\n"
  if [[ -f "${GEOLIB_DIR}/geoids/egm96-5.pgm" ]] || has_nonempty_dir "${GEOLIB_DIR}/geoids"; then
    ok "GeographicLib geoids dataset present (${GEOLIB_DIR}/geoids)"
  else
    miss "GeographicLib geoids dataset MISSING (${GEOLIB_DIR}/geoids/egm96-5.pgm) -> mavros_node will fail without this!"
    missing_count=$((missing_count + 1))
  fi

  if has_nonempty_dir "${GEOLIB_DIR}/gravity"; then
    ok "GeographicLib gravity dataset present (${GEOLIB_DIR}/gravity)"
  else
    miss "GeographicLib gravity dataset MISSING (${GEOLIB_DIR}/gravity)"
    missing_count=$((missing_count + 1))
  fi

  if has_nonempty_dir "${GEOLIB_DIR}/magnetic"; then
    ok "GeographicLib magnetic dataset present (${GEOLIB_DIR}/magnetic)"
  else
    miss "GeographicLib magnetic dataset MISSING (${GEOLIB_DIR}/magnetic)"
    missing_count=$((missing_count + 1))
  fi

  # 4. dialout group membership
  printf "\n${C_BOLD}[4/5] Serial Permissions (dialout group)${C_RESET}\n"
  local user_groups active_groups
  user_groups="$(id -nG "${target_user}" 2>/dev/null || id -nG)"
  active_groups="$(id -nG 2>/dev/null || true)"
  if printf "%s" "${user_groups}" | tr ' ' '\n' | grep -qx "dialout"; then
    if printf "%s" "${active_groups}" | tr ' ' '\n' | grep -qx "dialout"; then
      ok "User '${target_user}' is in 'dialout' group (active in current shell)"
    else
      warn "User '${target_user}' is in 'dialout' (/etc/group), but current shell has not reloaded groups yet -> run 'newgrp dialout' or re-login"
    fi
  else
    miss "User '${target_user}' is NOT in 'dialout' group (current groups: ${user_groups})"
    missing_count=$((missing_count + 1))
  fi

  # 5. Serial devices (/dev/ttyACM*, /dev/ttyAMA*, /dev/ttyUSB*)
  printf "\n${C_BOLD}[5/5] Pixhawk 6C Serial Ports${C_RESET}\n"
  local found_serial=0
  local candidate
  for candidate in /dev/ttyACM0 /dev/ttyAMA0 /dev/ttyUSB0; do
    if [[ -e "${candidate}" ]]; then
      ok "Detected ${candidate} -> $(ls -l "${candidate}")"
      found_serial=1
    else
      info "Port ${candidate} not currently attached"
    fi
  done

  # Also report any non-zero numbered ttyACM*/ttyAMA*/ttyUSB* ports
  local extra_ports=()
  local p
  for p in /dev/ttyACM* /dev/ttyAMA* /dev/ttyUSB*; do
    [[ -e "${p}" ]] || continue
    case "${p}" in
      /dev/ttyACM0|/dev/ttyAMA0|/dev/ttyUSB0) ;;
      *) extra_ports+=("${p}") ;;
    esac
  done
  if [[ "${#extra_ports[@]}" -gt 0 ]]; then
    for p in "${extra_ports[@]}"; do
      ok "Detected additional serial port ${p} -> $(ls -l "${p}")"
      found_serial=1
    done
  fi

  if [[ "${found_serial}" -eq 0 ]]; then
    if [[ "${platform}" == "WSL2" ]]; then
      warn "No serial FCU attached right now. For WSL2 bench testing, run in Windows PowerShell (Admin):"
      info "  usbipd list  ->  usbipd bind --busid <BUSID>  ->  usbipd attach --wsl --busid <BUSID>"
    else
      warn "No serial FCU detected (/dev/ttyACM0, /dev/ttyAMA0, /dev/ttyUSB0). Check USB or Pi 5 TELEM2 UART config."
    fi
  fi

  printf "\n${C_BOLD}----------------------------------------------------------------------${C_RESET}\n"
  if [[ "${missing_count}" -eq 0 ]]; then
    ok "All MAVROS / GeographicLib / pymavlink / dialout prerequisites are satisfied!"
  else
    warn "${missing_count} prerequisite item(s) missing. Run the idempotent installer:"
    printf "         ${C_BOLD}./scripts/setup_mavlink_pixhawk.sh --install${C_RESET}\n"
  fi
  printf "${C_BOLD}----------------------------------------------------------------------${C_RESET}\n"

  if [[ "${STRICT_CHECK}" -eq 1 && "${missing_count}" -gt 0 ]]; then
    return 1
  fi
  return 0
}

run_install() {
  local sudo_cmd=""
  if [[ "${EUID}" -ne 0 ]]; then
    if ! command -v sudo >/dev/null 2>&1; then
      miss "'sudo' is required when not running as root."
      exit 1
    fi
    sudo_cmd="sudo"
  fi

  local target_user
  target_user="$(resolve_target_user)"

  printf "${C_BOLD}======================================================================${C_RESET}\n"
  printf "${C_BOLD} Installing MAVROS, GeographicLib Datasets & pymavlink (ROS 2 Jazzy)  ${C_RESET}\n"
  printf "${C_BOLD}======================================================================${C_RESET}\n"

  if [[ ! -f "${ROS_SETUP}" ]]; then
    miss "ROS 2 Jazzy (${ROS_SETUP}) was not found. Install ros-jazzy-desktop / ros-jazzy-ros-base first."
    exit 1
  fi

  # 1. Install APT packages idempotently
  local required_apt=(
    "ros-jazzy-mavros"
    "ros-jazzy-mavros-extras"
    "ros-jazzy-mavros-msgs"
    "geographiclib-tools"
    "python3-serial"
  )
  local missing_apt=()
  local pkg
  for pkg in "${required_apt[@]}"; do
    if ! is_dpkg_installed "${pkg}"; then
      missing_apt+=("${pkg}")
    fi
  done

  local apt_updated=0
  if [[ "${#missing_apt[@]}" -gt 0 ]]; then
    info "Updating APT package index..."
    ${sudo_cmd} apt-get update
    apt_updated=1
    info "Installing APT packages: ${missing_apt[*]}"
    ${sudo_cmd} env DEBIAN_FRONTEND=noninteractive apt-get install -y "${missing_apt[@]}"
  else
    ok "All required MAVROS & GeographicLib APT packages are already installed."
  fi

  # 2. Install pymavlink idempotently (APT if available, pip fallback on Ubuntu 24.04 Noble)
  if has_pymavlink; then
    ok "Python 'pymavlink' is already installed."
  else
    if [[ "${apt_updated}" -eq 0 ]]; then
      ${sudo_cmd} apt-get update
      apt_updated=1
    fi
    if apt-cache show python3-pymavlink >/dev/null 2>&1; then
      info "Installing 'python3-pymavlink' via APT..."
      ${sudo_cmd} env DEBIAN_FRONTEND=noninteractive apt-get install -y python3-pymavlink
    else
      info "'python3-pymavlink' is not in Ubuntu Noble APT archive; installing via python3-pip..."
      if ! is_dpkg_installed "python3-pip"; then
        ${sudo_cmd} env DEBIAN_FRONTEND=noninteractive apt-get install -y python3-pip
      fi
      ${sudo_cmd} python3 -m pip install --break-system-packages pymavlink
    fi
    ok "Python 'pymavlink' installed."
  fi

  # 3. Install GeographicLib datasets (geoids, gravity, magnetic) idempotently
  if [[ -f "${GEOLIB_DIR}/geoids/egm96-5.pgm" ]] && \
     has_nonempty_dir "${GEOLIB_DIR}/gravity" && \
     has_nonempty_dir "${GEOLIB_DIR}/magnetic"; then
    ok "GeographicLib datasets (geoids, gravity, magnetic) are already installed."
  else
    if [[ -f "${MAVROS_GEOLIB_INSTALLER}" ]]; then
      info "Running MAVROS GeographicLib dataset installer (${MAVROS_GEOLIB_INSTALLER})..."
      ${sudo_cmd} bash "${MAVROS_GEOLIB_INSTALLER}"
    fi

    # Ensure individual datasets are populated if script skipped any
    if [[ ! -f "${GEOLIB_DIR}/geoids/egm96-5.pgm" ]] && command -v geographiclib-get-geoids >/dev/null 2>&1; then
      info "Fetching GeographicLib geoids dataset (egm96-5)..."
      ${sudo_cmd} geographiclib-get-geoids egm96-5
    fi
    if ! has_nonempty_dir "${GEOLIB_DIR}/gravity" && command -v geographiclib-get-gravity >/dev/null 2>&1; then
      info "Fetching GeographicLib gravity dataset (egm96)..."
      ${sudo_cmd} geographiclib-get-gravity egm96
    fi
    if ! has_nonempty_dir "${GEOLIB_DIR}/magnetic" && command -v geographiclib-get-magnetic >/dev/null 2>&1; then
      info "Fetching GeographicLib magnetic dataset (emm2015)..."
      ${sudo_cmd} geographiclib-get-magnetic emm2015
    fi
    ok "GeographicLib datasets installed."
  fi

  # 4. Add target user to dialout group idempotently
  if id -nG "${target_user}" | tr ' ' '\n' | grep -qx "dialout"; then
    ok "User '${target_user}' is already a member of 'dialout'."
  else
    info "Adding user '${target_user}' to 'dialout' group..."
    ${sudo_cmd} usermod -aG dialout "${target_user}"
    warn "Group membership updated for '${target_user}'. Run 'newgrp dialout' (or log out/in) to activate in current terminal."
  fi

  printf "\n"
  run_check
}

# Parse CLI arguments
while [[ "$#" -gt 0 ]]; do
  case "$1" in
    --check)
      MODE="check"
      shift
      ;;
    --install)
      MODE="install"
      shift
      ;;
    --probe)
      if [[ "$#" -lt 2 || "${2:-}" == --* ]]; then
        PROBE_DEV="/dev/ttyACM0"
        shift
      else
        PROBE_DEV="$2"
        shift 2
      fi
      ;;
    --baud)
      if [[ "$#" -lt 2 ]]; then
        miss "--baud requires a baudrate argument (e.g., 921600)"
        exit 1
      fi
      PROBE_BAUD="$2"
      shift 2
      ;;
    --timeout)
      if [[ "$#" -lt 2 ]]; then
        miss "--timeout requires seconds argument (e.g., 8)"
        exit 1
      fi
      PROBE_TIMEOUT="$2"
      shift 2
      ;;
    --strict)
      STRICT_CHECK=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      miss "Unknown argument: $1"
      usage
      exit 1
      ;;
  esac
done

# Default mode: if neither --check, --install, nor --probe specified, run --check
if [[ -z "${MODE}" && -z "${PROBE_DEV}" ]]; then
  MODE="check"
fi

if [[ "${MODE}" == "install" ]]; then
  run_install
elif [[ "${MODE}" == "check" ]]; then
  run_check
fi

if [[ -n "${PROBE_DEV}" ]]; then
  run_probe "${PROBE_DEV}" "${PROBE_BAUD}" "${PROBE_TIMEOUT}"
fi
