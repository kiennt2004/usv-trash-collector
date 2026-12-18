#!/usr/bin/env python3
"""
Node Cầu nối Phần cứng Servo Số Feetech ST3215 & Tri nhận Camera AI (`camera_pan_bridge_node`).

Tuân thủ nghiêm ngặt kiến trúc USV Thu gom Rác Tự hành (.agents/rules/usv-ros2.md)
và hợp đồng dữ liệu 2 chiều `usv_interfaces` (.agents/skills/usv-interfaces/SKILL.md):
  1. Giao thức & Trình điều khiển Servo Số Feetech ST3215 (`ST3215Protocol`, `ST3215Driver`):
     - Khung gói tin bán song công STS/SCS chuẩn:
       `0xFF 0xFF ID LEN INST PARAMS... CHECKSUM`,
       `CHECKSUM = (~(ID + LEN + INST + sum(PARAMS))) & 0xFF`.
     - Ánh xạ góc chuẩn ROS REP-103 FLU `pan_angle_rad` (`+` quay TRÁI, `-` quay PHẢI,
       kẹp biên `[-max_pan_rad, +max_pan_rad]`, mặc định `±135°`, hỗ trợ cấu hình `±150°`
       và đảo chiều lắp đặt `invert_servo_dir`) <-> xung 12-bit (`0..4095`, tâm `2048 = 0.0 rad`).
     - Giao tiếp `pyserial` (`1000000` bps, `timeout=0.005s`) khi có cổng `/dev/ttyUSB0`,
       tự động fallback mượt sang chế độ mô phỏng `dry_run` không crash khi chạy trên WSL2,
       theo dõi chính xác `is_pan_moving = abs(omega_pan) > 0.15` rad/s.
  2. Bộ Điều khiển Cổ Xoay 3 Chế độ & Phát `/usv/camera_mount_state` (`MountPoseState` @ 50 Hz):
     - Đọc góc nghiêng `roll_rad`, `pitch_rad` từ `/usv/imu/data`.
     - Chế độ (a) `EXTERNAL_CMD`: Bám lệnh `/usv/mission_pan_cmd` (ưu tiên tuyệt đối khi
       `mission_manager` đang dừng quét xác nhận `POST_CAPTURE_360_SCAN`).
     - Chế độ (b) `IBVS_TRASH`: Visual Servoing khóa mục tiêu `CLASS_TRASH` trên ảnh
       (`norm_x_error` thuộc `[-1, +1]`, `+` lệch trái -> tăng `+pan_angle_rad` sang trái)
       với bộ lọc EMA (`alpha = 0.35`), vùng chết `|e| <= 0.04` chống rung và luật P+D
       giới hạn tốc độ biến thiên (slew-rate limit).
     - Chế độ (c) `STANDALONE_SWEEP`: Tự động quét theo nấc có thời gian dừng ổn định
       (dwell stabilization) khi chạy độc lập chưa có lệnh ngoài hoặc mục tiêu rác.
  3. Cầu nối Tri nhận Camera AI Thực (`/usv/env_state` -> `/camera_obstacles` `PointCloud2` @ 10 Hz):
     - Loại bỏ bản tin trễ (`now - header.stamp > 0.35 s` khi `stamp > 0`).
     - Ngắt khẩn cấp: xuất `Twist` bằng `0` lên `/cmd_vel` ngay khi `person_alert == True`
       hoặc `system_status == STATUS_FAULT`.
     - Khi `not is_pan_moving`: trải điểm ngang vuông góc tia nhìn theo bề rộng vật cản
       `width_plane_m` (bước `~0.06 m`, bán kính dự phòng `0.12 m` khi `not size_valid`)
       cho `CLASS_OBSTACLE` và rác quá khổ (`CLASS_TRASH` có `width_plane_m > 0.18 m`),
       kết hợp biên bờ `ShorelineContour` (`mask_valid == True`), biến đổi sang lưới nhớ
       tạm thời `15.0 s` trên khung `odom` (`grid_cell_m = 0.10`), xóa ô hết hạn và chiếu
       ngược về `base_link` (`z = 0.10 m`) cấp cho Nav2 Costmap.
  4. Lõi tính toán viết bằng Python thuần 100% (KHÔNG phụ thuộc `numpy`), tự động fallback
     khi chưa nạp `rclpy` hoặc `pyserial` để `pytest` chạy độc lập mọi nơi.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import os
import struct
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

try:
    import serial  # type: ignore[import-untyped]

    SERIAL_AVAILABLE = True
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]
    SERIAL_AVAILABLE = False

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from std_msgs.msg import Bool, Float32, Header, String

    RCLPY_AVAILABLE = True
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Twist = None  # type: ignore[assignment]
    Odometry = None  # type: ignore[assignment]
    Imu = None  # type: ignore[assignment]
    PointCloud2 = None  # type: ignore[assignment]
    PointField = None  # type: ignore[assignment]
    Bool = None  # type: ignore[assignment]
    Float32 = None  # type: ignore[assignment]
    Header = None  # type: ignore[assignment]
    String = None  # type: ignore[assignment]
    RCLPY_AVAILABLE = False

try:
    from usv_interfaces.msg import (
        DetectedObject,
        EnvironmentState,
        MountPoseState,
        ShorelineContour,
    )

    USV_INTERFACES_AVAILABLE = True
except ImportError:  # pragma: no cover
    DetectedObject = None  # type: ignore[assignment]
    EnvironmentState = None  # type: ignore[assignment]
    MountPoseState = None  # type: ignore[assignment]
    ShorelineContour = None  # type: ignore[assignment]
    USV_INTERFACES_AVAILABLE = False

from usv_navigation.trash_registry import base_to_map, camera_flu_to_base, map_to_base

# ============================================================================
# Hằng số hợp đồng dữ liệu usv_interfaces (dùng được cả khi không có rclpy)
# ============================================================================
CLASS_TRASH: int = 0
CLASS_OBSTACLE: int = 1
CLASS_PERSON: int = 2

STATUS_READY: int = 0
STATUS_RUNNING: int = 1
STATUS_DEGRADED: int = 2
STATUS_FAULT: int = 3

CONTOUR_SHORE: int = 0
CONTOUR_OBSTACLE: int = 1

# ============================================================================
# Hằng số giao thức Servo số Feetech STS / ST3215
# ============================================================================
ST3215_HEADER: int = 0xFF
INST_PING: int = 0x01
INST_READ: int = 0x02
INST_WRITE: int = 0x03

STS_TORQUE_ENABLE: int = 40
STS_ACC: int = 41
STS_GOAL_POSITION_L: int = 42
STS_GOAL_TIME_L: int = 44
STS_GOAL_SPEED_L: int = 46
STS_PRESENT_POSITION_L: int = 56
STS_PRESENT_SPEED_L: int = 58

ST3215_TICKS_PER_REV: int = 4096
ST3215_MIN_TICK: int = 0
ST3215_MAX_TICK: int = 4095
ST3215_CENTER_TICK: int = 2048

# Hằng số chế độ điều khiển cổ xoay
PAN_MODE_EXTERNAL: str = "EXTERNAL_CMD"
PAN_MODE_IBVS: str = "IBVS_TRASH"
PAN_MODE_SWEEP: str = "STANDALONE_SWEEP"

STATE_SCAN_360: str = "POST_CAPTURE_360_SCAN"


def sanitize_finite(value: float, fallback: float = 0.0) -> float:
    """Trả về số thực hữu hạn; thay thế NaN / Inf bằng giá trị dự phòng an toàn."""
    val = float(value)
    return val if math.isfinite(val) else float(fallback)


def clamp(value: float, low: float, high: float) -> float:
    """Kẹp giá trị số thực trong đoạn [low, high] an toàn với NaN / Inf."""
    lo = min(float(low), float(high))
    hi = max(float(low), float(high))
    val = sanitize_finite(value, 0.0)
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Chuyển đổi quaternion (x, y, z, w) sang góc Euler (roll, pitch, yaw) chuẩn REP-103 FLU."""
    x = sanitize_finite(qx, 0.0)
    y = sanitize_finite(qy, 0.0)
    z = sanitize_finite(qz, 0.0)
    w = sanitize_finite(qw, 1.0)

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def pack_pointcloud2_bytes(points_xyz: Sequence[Tuple[float, float, float]]) -> bytes:
    """Đóng gói nhị phân mảng điểm (x, y, z) chuẩn FLOAT32 little-endian (12 byte/điểm)."""
    point_step = 12
    buf = bytearray(point_step * len(points_xyz))
    for idx, (px, py, pz) in enumerate(points_xyz):
        struct.pack_into("<fff", buf, idx * point_step, float(px), float(py), float(pz))
    return bytes(buf)


# ============================================================================
# 1. GIAO THỨC & TRÌNH ĐIỀU KHIỂN SERVO SỐ FEETECH ST3215
# ============================================================================


@dataclass(frozen=True)
class ST3215Packet:
    """Gói tin Feetech STS/SCS đã giải mã và xác thực checksum."""

    servo_id: int
    length: int
    inst_or_err: int
    params: bytes
    checksum: int


class ST3215Protocol:
    """
    Bộ mã hóa / giải mã gói tin bán song công và quy đổi tọa độ cho Feetech ST3215.

    - Khung gói tin: `0xFF 0xFF ID LEN INST/ERR PARAMS... CHECKSUM`
    - `LEN = len(PARAMS) + 2`
    - `CHECKSUM = (~(ID + LEN + INST/ERR + sum(PARAMS))) & 0xFF`
    - Độ phân giải từ tính 12-bit: `0..4095` xung = `360°` (`4096` bước / `2*pi` rad),
      vị trí giữa `2048` ứng với `pan_angle_rad = 0.0 rad` (nhìn thẳng mũi tàu `+X`).
    """

    HEADER = ST3215_HEADER
    INST_PING = INST_PING
    INST_READ = INST_READ
    INST_WRITE = INST_WRITE

    STS_TORQUE_ENABLE = STS_TORQUE_ENABLE
    STS_ACC = STS_ACC
    STS_GOAL_POSITION_L = STS_GOAL_POSITION_L
    STS_GOAL_TIME_L = STS_GOAL_TIME_L
    STS_GOAL_SPEED_L = STS_GOAL_SPEED_L
    STS_PRESENT_POSITION_L = STS_PRESENT_POSITION_L
    STS_PRESENT_SPEED_L = STS_PRESENT_SPEED_L

    TICKS_PER_REV = ST3215_TICKS_PER_REV
    MIN_TICK = ST3215_MIN_TICK
    MAX_TICK = ST3215_MAX_TICK
    CENTER_TICK = ST3215_CENTER_TICK
    RAD_TO_TICKS: float = float(ST3215_TICKS_PER_REV) / (2.0 * math.pi)
    TICKS_TO_RAD: float = (2.0 * math.pi) / float(ST3215_TICKS_PER_REV)

    @staticmethod
    def compute_checksum(
        servo_id: int,
        length: int,
        inst_or_err: int,
        params: Sequence[int] = (),
    ) -> int:
        """Tính byte kiểm tra Feetech STS/SCS: `(~(ID + LEN + INST + sum(PARAMS))) & 0xFF`."""
        total = (
            (int(servo_id) & 0xFF)
            + (int(length) & 0xFF)
            + (int(inst_or_err) & 0xFF)
            + sum(int(p) & 0xFF for p in params)
        )
        return (~total) & 0xFF

    @classmethod
    def encode_packet(
        cls,
        servo_id: int,
        instruction: int,
        params: Sequence[int] = (),
    ) -> bytes:
        """Đóng gói khung lệnh Feetech STS/SCS chuẩn `[0xFF, 0xFF, ID, LEN, INST, PARAMS..., CSUM]`."""
        sid = int(servo_id)
        if not (0 <= sid <= 0xFE):
            raise ValueError(f"servo_id phải thuộc [0, 254], nhận được {servo_id}")
        param_bytes = [int(p) & 0xFF for p in params]
        length = len(param_bytes) + 2
        if length > 0xFF:
            raise ValueError(f"Độ dài gói tin vượt quá 255 byte: {length}")
        inst = int(instruction) & 0xFF
        csum = cls.compute_checksum(sid, length, inst, param_bytes)
        return bytes([0xFF, 0xFF, sid, length, inst, *param_bytes, csum])

    @classmethod
    def encode_ping(cls, servo_id: int) -> bytes:
        """Tạo gói tin `INST_PING (0x01)` kiểm tra kết nối servo."""
        return cls.encode_packet(servo_id, cls.INST_PING, ())

    @classmethod
    def encode_read(cls, servo_id: int, reg_addr: int, read_len: int) -> bytes:
        """Tạo gói tin `INST_READ (0x02)` đọc `read_len` byte bắt đầu từ thanh ghi `reg_addr`."""
        if read_len <= 0 or read_len > 250:
            raise ValueError(f"read_len không hợp lệ: {read_len}")
        return cls.encode_packet(
            servo_id,
            cls.INST_READ,
            (int(reg_addr) & 0xFF, int(read_len) & 0xFF),
        )

    @classmethod
    def encode_write(cls, servo_id: int, reg_addr: int, data: Sequence[int]) -> bytes:
        """Tạo gói tin `INST_WRITE (0x03)` ghi chuỗi byte vào thanh ghi `reg_addr`."""
        if not data:
            raise ValueError("Dữ liệu ghi thanh ghi không được rỗng")
        return cls.encode_packet(
            servo_id,
            cls.INST_WRITE,
            (int(reg_addr) & 0xFF, *(int(b) & 0xFF for b in data)),
        )

    @classmethod
    def encode_goal_position(
        cls,
        servo_id: int,
        position_ticks: int,
        speed_ticks: int = 2400,
        acc: Optional[int] = 50,
    ) -> bytes:
        """
        Tạo lệnh ghi vị trí đích + vận tốc + gia tốc cho Feetech ST3215 (Little-Endian).

        - Mặc định ghi từ `STS_GOAL_POSITION_L = 42` (`[pos_L, pos_H, time_L=0, time_H=0, spd_L, spd_H]`)
          khi `acc is None`, hoặc ghi gộp liên tiếp từ `STS_ACC = 41`
          (`[acc, pos_L, pos_H, 0, 0, spd_L, spd_H]` — bao phủ `STS_GOAL_POSITION_L = 42..47`)
          khi truyền `acc` (`0..254`), tương thích 100% với `WritePosEx` của Feetech SDK.
        """
        pos = max(cls.MIN_TICK, min(cls.MAX_TICK, int(round(position_ticks))))
        spd = max(0, min(cls.MAX_TICK, int(round(speed_ticks))))
        pos_l = pos & 0xFF
        pos_h = (pos >> 8) & 0xFF
        spd_l = spd & 0xFF
        spd_h = (spd >> 8) & 0xFF

        if acc is None:
            return cls.encode_write(
                servo_id,
                cls.STS_GOAL_POSITION_L,
                (pos_l, pos_h, 0x00, 0x00, spd_l, spd_h),
            )

        acc_byte = max(0, min(254, int(round(acc))))
        return cls.encode_write(
            servo_id,
            cls.STS_ACC,
            (acc_byte, pos_l, pos_h, 0x00, 0x00, spd_l, spd_h),
        )

    @classmethod
    def encode_goal_position_at_42(
        cls,
        servo_id: int,
        position_ticks: int,
        speed_ticks: int = 2400,
        acc: int = 50,
    ) -> Tuple[bytes, bytes]:
        """
        Trả về cặp gói tin ghi riêng `STS_ACC (41)` và `STS_GOAL_POSITION_L (42)` nếu cần tách lệnh.
        """
        acc_pkt = cls.encode_write(servo_id, cls.STS_ACC, (max(0, min(254, int(acc))),))
        pos_pkt = cls.encode_goal_position(servo_id, position_ticks, speed_ticks, acc=None)
        return (acc_pkt, pos_pkt)

    @classmethod
    def encode_read_present_position(cls, servo_id: int, include_speed: bool = True) -> bytes:
        """Tạo gói tin đọc `STS_PRESENT_POSITION_L (56)` (2 byte vị trí, hoặc 4 byte kèm vận tốc)."""
        return cls.encode_read(servo_id, cls.STS_PRESENT_POSITION_L, 4 if include_speed else 2)

    @staticmethod
    def decode_signed_15bit(raw_u16: int) -> int:
        """Giải mã số nguyên dấu-độ-lớn 15-bit của Feetech STS (bit 15 = dấu âm)."""
        val = int(raw_u16) & 0xFFFF
        if val & 0x8000:
            return -(val & 0x7FFF)
        return val

    @classmethod
    def decode_packets(
        cls,
        raw: bytes,
        expected_id: Optional[int] = None,
    ) -> List[ST3215Packet]:
        """Quét bộ đệm byte và trích xuất tất cả các gói tin STS/SCS hợp lệ checksum."""
        buf = bytes(raw)
        n = len(buf)
        found: List[ST3215Packet] = []
        idx = 0
        while idx + 6 <= n:
            if buf[idx] != 0xFF or buf[idx + 1] != 0xFF:
                idx += 1
                continue
            sid = buf[idx + 2]
            if sid == 0xFF:
                # Xử lý trường hợp dính nhiều byte 0xFF dẫn đầu liên tiếp
                idx += 1
                continue
            length = buf[idx + 3]
            total_len = 4 + length
            if length < 2 or idx + total_len > n:
                idx += 1
                continue
            inst_or_err = buf[idx + 4]
            params = buf[idx + 5 : idx + total_len - 1]
            csum = buf[idx + total_len - 1]
            expected_csum = cls.compute_checksum(sid, length, inst_or_err, params)
            if csum == expected_csum:
                if expected_id is None or sid == int(expected_id):
                    found.append(
                        ST3215Packet(
                            servo_id=sid,
                            length=length,
                            inst_or_err=inst_or_err,
                            params=params,
                            checksum=csum,
                        )
                    )
                idx += total_len
            else:
                idx += 1
        return found

    @classmethod
    def decode_packet(
        cls,
        raw: bytes,
        expected_id: Optional[int] = None,
    ) -> Optional[ST3215Packet]:
        """Giải mã gói tin hợp lệ đầu tiên từ chuỗi byte nhận được."""
        packets = cls.decode_packets(raw, expected_id=expected_id)
        return packets[0] if packets else None

    @classmethod
    def decode_present_position_response(
        cls,
        raw: bytes,
        expected_id: Optional[int] = None,
        tx_echo: Optional[bytes] = None,
    ) -> Optional[Tuple[int, Optional[int], int]]:
        """
        Giải mã phản hồi đọc `STS_PRESENT_POSITION_L (56)`.

        Tự động bỏ qua bản sao dội âm TX (`tx_echo`) trên bus UART bán song công 1 dây.
        Trả về `(position_ticks, speed_ticks_or_none, status_error_byte)` hoặc `None`.
        """
        buf = bytes(raw)
        if tx_echo and buf.startswith(tx_echo):
            buf = buf[len(tx_echo) :]

        packets = cls.decode_packets(buf, expected_id=expected_id)
        for pkt in packets:
            # Nếu vẫn còn gói dội lệnh READ (INST_READ=0x02, params=[56, 2/4]) thì bỏ qua
            if (
                tx_echo is None
                and pkt.inst_or_err == cls.INST_READ
                and len(pkt.params) == 2
                and pkt.params[0] == cls.STS_PRESENT_POSITION_L
                and pkt.params[1] in (2, 4)
            ):
                continue
            if len(pkt.params) >= 2:
                raw_pos = pkt.params[0] | (pkt.params[1] << 8)
                pos_signed = cls.decode_signed_15bit(raw_pos)
                pos_ticks = max(cls.MIN_TICK, min(cls.MAX_TICK, pos_signed))
                spd_ticks: Optional[int] = None
                if len(pkt.params) >= 4:
                    raw_spd = pkt.params[2] | (pkt.params[3] << 8)
                    spd_ticks = cls.decode_signed_15bit(raw_spd)
                return (pos_ticks, spd_ticks, pkt.inst_or_err)
        return None

    @classmethod
    def angle_rad_to_ticks(
        cls,
        pan_angle_rad: float,
        max_pan_rad: float = math.radians(135.0),
        invert_servo_dir: bool = False,
    ) -> int:
        """
        Ánh xạ góc chuẩn ROS REP-103 FLU `pan_angle_rad` (+TRÁI, -PHẢI) sang xung 12-bit `0..4095`.

        - `0.0 rad` -> `2048`
        - Kẹp biên an toàn trong `[-abs(max_pan_rad), +abs(max_pan_rad)]` (mặc định `±135°`, hỗ trợ `±150°`).
        - `invert_servo_dir = False`: `+pan` (quay trái) -> `ticks > 2048`.
        - `invert_servo_dir = True`: `+pan` (quay trái) -> `ticks < 2048` (khi lắp úp ngược trục servo).
        """
        lim = min(math.pi, abs(sanitize_finite(max_pan_rad, math.radians(135.0))))
        clamped_rad = clamp(pan_angle_rad, -lim, lim)
        sign = -1.0 if invert_servo_dir else 1.0
        raw_ticks = cls.CENTER_TICK + sign * clamped_rad * cls.RAD_TO_TICKS
        return max(cls.MIN_TICK, min(cls.MAX_TICK, int(round(raw_ticks))))

    @classmethod
    def ticks_to_angle_rad(
        cls,
        ticks: int,
        invert_servo_dir: bool = False,
    ) -> float:
        """Ánh xạ ngược xung 12-bit `0..4095` (tâm `2048`) về góc FLU `pan_angle_rad` (rad)."""
        clamped_ticks = max(cls.MIN_TICK, min(cls.MAX_TICK, int(round(ticks))))
        sign = -1.0 if invert_servo_dir else 1.0
        return sign * float(clamped_ticks - cls.CENTER_TICK) * cls.TICKS_TO_RAD

    @classmethod
    def rad_s_to_speed_ticks(cls, speed_rad_s: float) -> int:
        """Quy đổi tốc độ góc (rad/s) sang đơn vị thanh ghi tốc độ ST3215 (xung/giây, `1..4095`)."""
        spd = abs(sanitize_finite(speed_rad_s, 0.0)) * cls.RAD_TO_TICKS
        return max(1, min(cls.MAX_TICK, int(round(spd))))

    @classmethod
    def speed_ticks_to_rad_s(cls, speed_ticks: int, invert_servo_dir: bool = False) -> float:
        """Quy đổi vận tốc có dấu từ thanh ghi ST3215 (xung/giây) sang vận tốc góc FLU (rad/s)."""
        sign = -1.0 if invert_servo_dir else 1.0
        return sign * float(speed_ticks) * cls.TICKS_TO_RAD


@dataclass
class ST3215DriverConfig:
    """Tham số cấu hình kết nối phần cứng & giới hạn động học của Servo ST3215."""

    port: str = "/dev/ttyUSB0"
    baudrate: int = 1000000
    timeout_sec: float = 0.005
    servo_id: int = 1
    max_pan_rad: float = math.radians(135.0)
    max_pan_speed_rad_s: float = 2.4
    servo_acc: int = 50
    invert_servo_dir: bool = False
    moving_omega_thresh_rad_s: float = 0.15
    force_dry_run: bool = False


@dataclass(frozen=True)
class ServoStepState:
    """Trạng thái tức thời của cổ xoay Servo ST3215 sau mỗi chu kỳ cập nhật 50 Hz."""

    pan_angle_rad: float
    goal_pan_rad: float
    omega_pan_rad_s: float
    is_pan_moving: bool
    position_ticks: int
    dry_run: bool


class ST3215Driver:
    """
    Trình điều khiển phần cứng Servo Số Feetech ST3215 qua UART bán song công (`1 Mbps`).

    - Tự động mở cổng `pyserial` khi `port` tồn tại (VD `/dev/ttyUSB0` trên Raspberry Pi 5).
    - Tự động chuyển sang chế độ mô phỏng động học `dry_run` không gây lỗi khi chạy trên
      máy trạm WSL2 không cắm cáp USB-UART hoặc chưa cài `pyserial`.
    - Tính toán tốc độ góc tức thời `omega_pan_rad_s` và cờ `is_pan_moving = |omega_pan| > 0.15` rad/s.
    """

    def __init__(
        self,
        config: Optional[ST3215DriverConfig] = None,
        serial_handle: Optional[Any] = None,
    ) -> None:
        self.config: ST3215DriverConfig = config if config is not None else ST3215DriverConfig()
        self._serial: Optional[Any] = None
        self.dry_run: bool = True
        self.io_error_count: int = 0

        self.present_pan_rad: float = 0.0
        self.goal_pan_rad: float = 0.0
        self.omega_pan_rad_s: float = 0.0
        self.is_pan_moving: bool = False
        self.present_ticks: int = ST3215_CENTER_TICK
        self._last_sent_goal_ticks: Optional[int] = None
        self._tx_cycle_counter: int = 0

        if serial_handle is not None:
            self._serial = serial_handle
            self.dry_run = False
        else:
            self._try_open_serial()

    def _try_open_serial(self) -> None:
        if self.config.force_dry_run or not SERIAL_AVAILABLE or not self.config.port:
            self.dry_run = True
            return
        if self.config.port.startswith("/") and not os.path.exists(self.config.port):
            self.dry_run = True
            return
        try:
            self._serial = serial.Serial(
                port=self.config.port,
                baudrate=int(self.config.baudrate),
                timeout=float(self.config.timeout_sec),
                write_timeout=float(self.config.timeout_sec),
            )
            self.dry_run = False
        except Exception:  # noqa: BLE001
            self._serial = None
            self.dry_run = True

    def clamp_pan_angle(self, angle_rad: float) -> float:
        """Kẹp góc mục tiêu vào miền cho phép `[-max_pan_rad, +max_pan_rad]`."""
        lim = min(math.pi, abs(sanitize_finite(self.config.max_pan_rad, math.radians(135.0))))
        return clamp(angle_rad, -lim, lim)

    def set_goal_angle_rad(self, angle_rad: float) -> float:
        """Đặt góc xoay mục tiêu (rad, chuẩn FLU `+` quay trái) và trả về góc sau kẹp biên."""
        self.goal_pan_rad = self.clamp_pan_angle(angle_rad)
        return self.goal_pan_rad

    def ping(self) -> bool:
        """Gửi gói `INST_PING (0x01)` kiểm tra phản hồi thực từ servo (trả về True ở `dry_run`)."""
        if self.dry_run or self._serial is None:
            return True
        try:
            if hasattr(self._serial, "reset_input_buffer"):
                self._serial.reset_input_buffer()
            tx = ST3215Protocol.encode_ping(self.config.servo_id)
            self._serial.write(tx)
            raw = self._serial.read(len(tx) + 6)
            if raw.startswith(tx):
                raw = raw[len(tx) :]
            pkt = ST3215Protocol.decode_packet(raw, expected_id=self.config.servo_id)
            return pkt is not None
        except Exception:  # noqa: BLE001
            self.io_error_count += 1
            return False

    def _step_kinematic(self, dt: float) -> ServoStepState:
        step_dt = max(0.0, sanitize_finite(dt, 0.0))
        max_spd = max(0.05, sanitize_finite(self.config.max_pan_speed_rad_s, 2.4))
        err = self.goal_pan_rad - self.present_pan_rad

        if step_dt <= 0.0:
            omega = 0.0
        else:
            max_step = max_spd * step_dt
            if abs(err) <= max_step:
                omega = err / step_dt
                self.present_pan_rad = self.goal_pan_rad
            else:
                delta = math.copysign(max_step, err)
                omega = delta / step_dt
                self.present_pan_rad += delta

        self.present_pan_rad = self.clamp_pan_angle(self.present_pan_rad)
        self.omega_pan_rad_s = omega
        self.is_pan_moving = abs(self.omega_pan_rad_s) > float(
            self.config.moving_omega_thresh_rad_s
        )
        self.present_ticks = ST3215Protocol.angle_rad_to_ticks(
            self.present_pan_rad,
            max_pan_rad=self.config.max_pan_rad,
            invert_servo_dir=self.config.invert_servo_dir,
        )
        return ServoStepState(
            pan_angle_rad=self.present_pan_rad,
            goal_pan_rad=self.goal_pan_rad,
            omega_pan_rad_s=self.omega_pan_rad_s,
            is_pan_moving=self.is_pan_moving,
            position_ticks=self.present_ticks,
            dry_run=self.dry_run,
        )

    def step(self, dt: float) -> ServoStepState:
        """
        Thực thi một nhịp điều khiển & đọc phản hồi servo (mặc định 50 Hz -> `dt = 0.02 s`).
        """
        if self.dry_run or self._serial is None:
            return self._step_kinematic(dt)

        step_dt = max(0.0, sanitize_finite(dt, 0.02))
        goal_ticks = ST3215Protocol.angle_rad_to_ticks(
            self.goal_pan_rad,
            max_pan_rad=self.config.max_pan_rad,
            invert_servo_dir=self.config.invert_servo_dir,
        )
        speed_ticks = ST3215Protocol.rad_s_to_speed_ticks(self.config.max_pan_speed_rad_s)
        self._tx_cycle_counter += 1

        try:
            # 1. Ghi lệnh vị trí mới khi thay đổi xung mục tiêu (hoặc làm tươi mỗi 25 chu kỳ)
            if (
                self._last_sent_goal_ticks != goal_ticks
                or (self._tx_cycle_counter % 25) == 0
            ):
                if hasattr(self._serial, "reset_input_buffer"):
                    self._serial.reset_input_buffer()
                tx_write = ST3215Protocol.encode_goal_position(
                    servo_id=self.config.servo_id,
                    position_ticks=goal_ticks,
                    speed_ticks=speed_ticks,
                    acc=self.config.servo_acc,
                )
                self._serial.write(tx_write)
                if self.config.servo_id != 0xFE:
                    # Đọc xả phản hồi xác nhận 6 byte (kèm echo nếu có) để sạch đường truyền
                    self._serial.read(len(tx_write) + 6)
                self._last_sent_goal_ticks = goal_ticks

            # 2. Đọc vị trí thực tế (và tốc độ thực tế) từ STS_PRESENT_POSITION_L (56)
            if hasattr(self._serial, "reset_input_buffer"):
                self._serial.reset_input_buffer()
            tx_read = ST3215Protocol.encode_read_present_position(
                self.config.servo_id, include_speed=True
            )
            self._serial.write(tx_read)
            rx_raw = self._serial.read(len(tx_read) + 10)

            decoded = ST3215Protocol.decode_present_position_response(
                rx_raw,
                expected_id=self.config.servo_id,
                tx_echo=tx_read,
            )
            if decoded is not None:
                pos_ticks, spd_ticks, _err = decoded
                new_pan_rad = ST3215Protocol.ticks_to_angle_rad(
                    pos_ticks,
                    invert_servo_dir=self.config.invert_servo_dir,
                )
                if step_dt > 1.0e-5:
                    omega_fd = (new_pan_rad - self.present_pan_rad) / step_dt
                elif spd_ticks is not None:
                    omega_fd = ST3215Protocol.speed_ticks_to_rad_s(
                        spd_ticks,
                        invert_servo_dir=self.config.invert_servo_dir,
                    )
                else:
                    omega_fd = 0.0

                if spd_ticks is not None and step_dt > 1.0e-5:
                    omega_reg = ST3215Protocol.speed_ticks_to_rad_s(
                        spd_ticks,
                        invert_servo_dir=self.config.invert_servo_dir,
                    )
                    # Kết hợp đạo hàm vị trí và thanh ghi tốc độ để bắt chính xác lúc đang quay
                    omega = omega_reg if abs(omega_reg) > abs(omega_fd) else omega_fd
                else:
                    omega = omega_fd

                self.present_ticks = pos_ticks
                self.present_pan_rad = new_pan_rad
                self.omega_pan_rad_s = omega
                self.is_pan_moving = abs(self.omega_pan_rad_s) > float(
                    self.config.moving_omega_thresh_rad_s
                )
                return ServoStepState(
                    pan_angle_rad=self.present_pan_rad,
                    goal_pan_rad=self.goal_pan_rad,
                    omega_pan_rad_s=self.omega_pan_rad_s,
                    is_pan_moving=self.is_pan_moving,
                    position_ticks=self.present_ticks,
                    dry_run=False,
                )
        except Exception:  # noqa: BLE001
            self.io_error_count += 1

        # Dự phòng mượt nếu 1 gói UART bị nhiễu / timeout tạm thời
        return self._step_kinematic(step_dt)

    def close(self) -> None:
        """Đóng cổng serial an toàn khi hủy node."""
        if self._serial is not None:
            try:
                if hasattr(self._serial, "close"):
                    self._serial.close()
            except Exception:  # noqa: BLE001
                pass
            self._serial = None


# ============================================================================
# 2. BỘ ĐIỀU KHIỂN CỔ XOAY 3 CHẾ ĐỘ (EXTERNAL / IBVS / STANDALONE SWEEP)
# ============================================================================


@dataclass
class PanControllerConfig:
    """Tham số điều khiển cổ xoay 3 chế độ (External 360-Scan, IBVS P+D, Standalone Sweep)."""

    max_pan_rad: float = math.radians(135.0)
    # Tham số IBVS Visual Servoing
    enable_ibvs: bool = True
    ibvs_ema_alpha: float = 0.35
    ibvs_deadband: float = 0.04
    ibvs_kp_rad_s: float = 1.50
    ibvs_kd_rad: float = 0.14
    ibvs_max_slew_rad_s: float = 1.80
    ibvs_default_dt_sec: float = 0.10
    ibvs_target_timeout_sec: float = 0.50
    min_trash_confidence: float = 0.45
    max_collectible_width_m: float = 0.18
    # Tham số lệnh ngoài (/usv/mission_pan_cmd)
    external_cmd_timeout_sec: float = 2.50
    # Tham số tự động quét độc lập (Standalone Sweep)
    enable_standalone_sweep: bool = True
    sweep_step_rad: float = math.radians(45.0)
    sweep_dwell_sec: float = 0.50
    sweep_settle_tol_rad: float = 0.06


class PanControllerCore:
    """
    Bộ điều phối góc quay cổ camera 3 chế độ bằng Python thuần:
      (a) `EXTERNAL_CMD`: Theo dõi `/usv/mission_pan_cmd` (ưu tiên cao nhất trong lúc
          `POST_CAPTURE_360_SCAN` để đảm bảo quét đủ 360° không bị cắt ngang).
      (b) `IBVS_TRASH`: Khóa mục tiêu `CLASS_TRASH` vào tâm ảnh dựa trên `norm_x_error`
          (`[-1, +1]`, `+` lệch trái -> quay trái `+pan`), lọc nhiễu sóng bằng EMA
          (`alpha = 0.35`), vùng chết `|e| <= 0.04` và bước điều khiển P+D giới hạn gia tốc.
      (c) `STANDALONE_SWEEP`: Quét qua lại (ping-pong) các mốc góc với thời gian dừng
          chờ ổn định (`sweep_dwell_sec`) khi không có mục tiêu rác hay lệnh ngoài.
    """

    def __init__(self, config: Optional[PanControllerConfig] = None) -> None:
        self.config: PanControllerConfig = (
            config if config is not None else PanControllerConfig()
        )
        self.roll_rad: float = 0.0
        self.pitch_rad: float = 0.0
        self.mission_state: str = ""
        self.active_mode: str = PAN_MODE_SWEEP

        # Trạng thái External Command
        self.external_pan_cmd_rad: float = 0.0
        self.last_external_cmd_sec: Optional[float] = None

        # Trạng thái IBVS Visual Servoing
        self.locked_track_id: int = -1
        self.ibvs_ema_error: Optional[float] = None
        self.ibvs_target_pan_rad: Optional[float] = None
        self.last_ibvs_update_sec: Optional[float] = None
        self.last_ibvs_omega_cmd: float = 0.0

        # Trạng thái Standalone Sweep (ping-pong mượt không giật 270°)
        self.sweep_angles: List[float] = self._build_sweep_angles()
        self._sweep_idx: int = len(self.sweep_angles) // 2
        self._sweep_dir: int = 1
        self._sweep_dwell_start_sec: Optional[float] = None

    def _build_sweep_angles(self) -> List[float]:
        lim = min(math.pi, abs(sanitize_finite(self.config.max_pan_rad, math.radians(135.0))))
        step = max(math.radians(15.0), abs(sanitize_finite(self.config.sweep_step_rad, math.radians(45.0))))
        angles: List[float] = []
        a = -lim
        while a <= lim + 1.0e-6:
            angles.append(round(clamp(a, -lim, lim), 6))
            a += step
        if not angles:
            angles = [0.0]
        return angles

    def clamp_pan(self, angle_rad: float) -> float:
        lim = min(math.pi, abs(sanitize_finite(self.config.max_pan_rad, math.radians(135.0))))
        return clamp(angle_rad, -lim, lim)

    def update_imu_quaternion(self, qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float]:
        """Cập nhật `roll_rad`, `pitch_rad` từ quaternion của `/usv/imu/data`."""
        r, p, _ = quat_to_rpy(qx, qy, qz, qw)
        self.roll_rad = r
        self.pitch_rad = p
        return (self.roll_rad, self.pitch_rad)

    def update_imu_rpy(self, roll_rad: float, pitch_rad: float) -> None:
        """Cập nhật trực tiếp góc `roll_rad`, `pitch_rad` (rad)."""
        self.roll_rad = sanitize_finite(roll_rad, 0.0)
        self.pitch_rad = sanitize_finite(pitch_rad, 0.0)

    def update_mission_state(self, state_str: str) -> None:
        """Ghi nhận trạng thái máy trạng thái nhiệm vụ từ `/usv/mission_state`."""
        self.mission_state = str(state_str or "").strip()

    def update_external_cmd(self, pan_cmd_rad: float, now_sec: float) -> float:
        """Nhận lệnh góc xoay từ `/usv/mission_pan_cmd` (`std_msgs/msg/Float32`)."""
        self.external_pan_cmd_rad = self.clamp_pan(pan_cmd_rad)
        self.last_external_cmd_sec = sanitize_finite(now_sec, 0.0)
        return self.external_pan_cmd_rad

    def reset_ibvs(self) -> None:
        """Xóa bộ lọc và khóa mục tiêu IBVS khi mất dấu rác hoặc chuyển sang quét 360°."""
        self.locked_track_id = -1
        self.ibvs_ema_error = None
        self.ibvs_target_pan_rad = None
        self.last_ibvs_update_sec = None
        self.last_ibvs_omega_cmd = 0.0

    def update_ibvs_error(
        self,
        norm_x_error: float,
        now_sec: float,
        current_pan_rad: Optional[float] = None,
        track_id: int = -1,
        dt_override: Optional[float] = None,
    ) -> float:
        """
        Thực hiện 1 nhịp điều khiển Visual Servoing (IBVS) theo sai số ngang ảnh `norm_x_error`:
          - `norm_x_error` thuộc `[-1.0, +1.0]` (`> 0`: vật lệch TRÁI tâm ảnh -> quay TRÁI `+pan`).
          - Lọc mượt EMA với hệ số `alpha = 0.35`.
          - Vùng chết `|e_ema| <= 0.04`: giữ nguyên góc đích, triệt tiêu dao động chattering.
          - Luật P+D kết hợp giới hạn tốc độ biến thiên `ibvs_max_slew_rad_s`.
        """
        t_now = sanitize_finite(now_sec, 0.0)
        e_raw = clamp(norm_x_error, -1.0, 1.0)
        tid = int(track_id)

        # Nếu đổi sang một track_id khác hoàn toàn thì khởi tạo lại bộ lọc EMA cho mục tiêu mới
        if tid >= 0 and self.locked_track_id >= 0 and tid != self.locked_track_id:
            self.ibvs_ema_error = None
        if tid >= 0:
            self.locked_track_id = tid

        if dt_override is not None:
            dt = max(1.0e-4, min(0.5, sanitize_finite(dt_override, self.config.ibvs_default_dt_sec)))
        elif self.last_ibvs_update_sec is None:
            dt = max(1.0e-4, sanitize_finite(self.config.ibvs_default_dt_sec, 0.10))
        else:
            raw_dt = t_now - self.last_ibvs_update_sec
            if raw_dt <= 1.0e-4:
                dt = max(1.0e-4, sanitize_finite(self.config.ibvs_default_dt_sec, 0.10))
            else:
                dt = min(0.5, raw_dt)

        alpha = clamp(self.config.ibvs_ema_alpha, 0.01, 1.0)
        if self.ibvs_ema_error is None:
            e_filt = e_raw
            de_dt = 0.0
        else:
            prev_e = self.ibvs_ema_error
            e_filt = alpha * e_raw + (1.0 - alpha) * prev_e
            de_dt = (e_filt - prev_e) / dt

        self.ibvs_ema_error = e_filt
        self.last_ibvs_update_sec = t_now

        if self.ibvs_target_pan_rad is None:
            base_pan = current_pan_rad if current_pan_rad is not None else 0.0
            self.ibvs_target_pan_rad = self.clamp_pan(base_pan)

        # Vùng chết |e_filt| <= 0.04: giữ nguyên góc pan mục tiêu, không nhích servo
        if abs(e_filt) <= abs(float(self.config.ibvs_deadband)):
            self.last_ibvs_omega_cmd = 0.0
            return self.ibvs_target_pan_rad

        omega_raw = (
            float(self.config.ibvs_kp_rad_s) * e_filt
            + float(self.config.ibvs_kd_rad) * de_dt
        )
        max_slew = max(0.05, abs(float(self.config.ibvs_max_slew_rad_s)))
        omega_cmd = clamp(omega_raw, -max_slew, max_slew)
        self.last_ibvs_omega_cmd = omega_cmd

        step_rad = omega_cmd * dt
        self.ibvs_target_pan_rad = self.clamp_pan(self.ibvs_target_pan_rad + step_rad)
        return self.ibvs_target_pan_rad

    def ingest_env_objects_for_ibvs(
        self,
        objects: Sequence[Any],
        now_sec: float,
        current_pan_rad: float,
    ) -> bool:
        """
        Chọn mục tiêu `CLASS_TRASH` thu gom được tốt nhất trong khung hình để cập nhật IBVS.

        Ưu tiên giữ `locked_track_id` đang bám để tránh nhảy mục tiêu qua lại khi có cụm rác;
        nếu chưa khóa thì chọn mảnh rác gần nhất (hoặc gần tâm ảnh nhất).
        Trả về `True` nếu tìm thấy mục tiêu rác hợp lệ và đã cập nhật IBVS.
        """
        if not self.config.enable_ibvs or self.mission_state == STATE_SCAN_360:
            return False

        candidates: List[Any] = []
        for obj in objects:
            if int(getattr(obj, "class_id", -1)) != CLASS_TRASH:
                continue
            conf = sanitize_finite(getattr(obj, "confidence", 0.0), 0.0)
            if conf < float(self.config.min_trash_confidence):
                continue
            size_valid = bool(getattr(obj, "size_valid", False))
            width_m = sanitize_finite(getattr(obj, "width_plane_m", 0.0), 0.0)
            if size_valid and width_m > float(self.config.max_collectible_width_m):
                # Rác quá khổ được chuyển thành vật cản né tránh, không khóa IBVS vớt
                continue
            inv_reason = str(getattr(obj, "invalid_reason", "") or "").strip().upper()
            if inv_reason in ("OUT_OF_WATER", "ABOVE_HORIZON"):
                continue
            norm_err = getattr(obj, "norm_x_error", float("nan"))
            if not math.isfinite(float(norm_err)):
                continue
            candidates.append(obj)

        if not candidates:
            return False

        chosen = None
        if self.locked_track_id >= 0:
            for obj in candidates:
                if int(getattr(obj, "track_id", -1)) == self.locked_track_id:
                    chosen = obj
                    break

        if chosen is None:
            def _score_key(o: Any) -> Tuple[int, float, float]:
                r_valid = bool(getattr(o, "range_valid", False))
                xm = sanitize_finite(getattr(o, "x_m", 99.0), 99.0)
                ym = sanitize_finite(getattr(o, "y_m", 99.0), 99.0)
                dist = math.hypot(xm, ym) if (r_valid and xm > 0.0) else 99.0
                return (0 if r_valid else 1, dist, abs(float(getattr(o, "norm_x_error", 0.0))))

            candidates.sort(key=_score_key)
            chosen = candidates[0]

        self.update_ibvs_error(
            norm_x_error=float(getattr(chosen, "norm_x_error", 0.0)),
            now_sec=now_sec,
            current_pan_rad=current_pan_rad,
            track_id=int(getattr(chosen, "track_id", -1)),
        )
        return True

    def _step_standalone_sweep(
        self,
        now_sec: float,
        current_pan_rad: float,
        is_pan_moving: bool,
    ) -> float:
        if not self.config.enable_standalone_sweep or not self.sweep_angles:
            return 0.0
        target = self.sweep_angles[self._sweep_idx]
        settled = (not is_pan_moving) and (
            abs(current_pan_rad - target) <= float(self.config.sweep_settle_tol_rad)
        )
        if not settled:
            self._sweep_dwell_start_sec = None
            return target

        if self._sweep_dwell_start_sec is None:
            self._sweep_dwell_start_sec = now_sec
            return target

        if (now_sec - self._sweep_dwell_start_sec) >= float(self.config.sweep_dwell_sec):
            self._sweep_dwell_start_sec = None
            if len(self.sweep_angles) > 1:
                next_idx = self._sweep_idx + self._sweep_dir
                if next_idx >= len(self.sweep_angles):
                    self._sweep_dir = -1
                    next_idx = len(self.sweep_angles) - 2
                elif next_idx < 0:
                    self._sweep_dir = 1
                    next_idx = 1
                self._sweep_idx = max(0, min(len(self.sweep_angles) - 1, next_idx))
            target = self.sweep_angles[self._sweep_idx]
        return target

    def step(
        self,
        now_sec: float,
        current_pan_rad: float,
        is_pan_moving: bool,
    ) -> Tuple[float, str]:
        """
        Quyết định góc xoay mục tiêu `(desired_pan_rad, active_mode)` ở nhịp 50 Hz.
        """
        t_now = sanitize_finite(now_sec, 0.0)
        ext_active = (
            self.last_external_cmd_sec is not None
            and (t_now - self.last_external_cmd_sec) <= float(self.config.external_cmd_timeout_sec)
            and (t_now - self.last_external_cmd_sec) >= -1.0e-3
        )
        ibvs_active = (
            self.config.enable_ibvs
            and self.ibvs_target_pan_rad is not None
            and self.last_ibvs_update_sec is not None
            and (t_now - self.last_ibvs_update_sec) <= float(self.config.ibvs_target_timeout_sec)
            and (t_now - self.last_ibvs_update_sec) >= -1.0e-3
        )

        # 1. Trong pha Dừng & Quét Xác nhận 360°, lệnh quét của mission_manager có quyền tuyệt đối
        if self.mission_state == STATE_SCAN_360 and ext_active:
            self.reset_ibvs()
            self.active_mode = PAN_MODE_EXTERNAL
            return (self.external_pan_cmd_rad, PAN_MODE_EXTERNAL)

        # 2. Khi có mục tiêu rác đang khóa trong khung hình -> IBVS bám mượt tốc độ cao
        if ibvs_active and self.ibvs_target_pan_rad is not None:
            self._sweep_dwell_start_sec = None
            self.active_mode = PAN_MODE_IBVS
            return (self.ibvs_target_pan_rad, PAN_MODE_IBVS)

        # Gỡ mục tiêu IBVS đã quá hạn để lần khóa tiếp theo đồng bộ từ góc servo thực tế
        if self.ibvs_target_pan_rad is not None:
            self.reset_ibvs()

        # 3. Khi có lệnh góc từ /usv/mission_pan_cmd (tuần tra C* / IACO / hướng sơ bộ)
        if ext_active:
            self._sweep_dwell_start_sec = None
            self.active_mode = PAN_MODE_EXTERNAL
            return (self.external_pan_cmd_rad, PAN_MODE_EXTERNAL)

        # 4. Chế độ tự hành quét độc lập (Standalone Sweep Mode) kèm thời gian dừng ổn định ảnh
        sweep_target = self._step_standalone_sweep(t_now, current_pan_rad, is_pan_moving)
        self.active_mode = PAN_MODE_SWEEP
        return (sweep_target, PAN_MODE_SWEEP)


# ============================================================================
# 3. CẦU NỐI TRI NHẬN CAMERA AI THỰC -> LƯỚI NHỚ TẠM THỜI 15S (/camera_obstacles)
# ============================================================================


@dataclass
class PerceptionBridgeConfig:
    """Tham số cầu nối `/usv/env_state` -> lưới nhớ 15.0s trên `odom` -> `/camera_obstacles`."""

    cam_x_mount_m: float = 0.14
    cam_y_mount_m: float = 0.0
    cam_z_mount_m: float = 0.163
    max_stale_age_sec: float = 0.35
    max_collectible_width_m: float = 0.18
    lateral_point_spacing_m: float = 0.06
    fallback_obstacle_radius_m: float = 0.12
    max_obstacle_width_m: float = 4.0
    min_range_m: float = 0.15
    max_range_m: float = 12.0
    voxel_decay_sec: float = 15.0
    grid_cell_m: float = 0.10
    obstacle_z_base_m: float = 0.10
    pan_history_max_len: int = 150
    # Đường biên tiếp giáp vật/nước: nội suy dày để không có khe lọt thân tàu 0.32 m
    contour_point_spacing_m: float = 0.08
    contour_max_bridge_gap_m: float = 1.0
    # Bờ nhớ lâu hơn vật cản (None = dùng chung voxel_decay_sec)
    shore_decay_sec: Optional[float] = None
    # "Bóng che" phía sau chuỗi điểm vật cản (vùng bị chính vật che khuất)
    obstacle_shadow_enabled: bool = True
    obstacle_shadow_depth_m: float = 0.60
    # Theo dõi vùng quanh thân đã được camera quét (cổng an toàn khi đi lùi)
    camera_hfov_rad: float = math.radians(66.0)
    rear_verify_window_sec: float = 10.0
    rear_dead_zone_half_rad: float = math.radians(12.0)
    rear_check_half_rad: float = math.radians(50.0)


@dataclass(frozen=True)
class EnvIngestResult:
    """Kết quả xử lý một bản tin `/usv/env_state`."""

    accepted: bool
    emergency_stop: bool
    stale_rejected: bool
    pan_moving_skipped: bool
    added_points_count: int
    promoted_oversized_trash_count: int


def extract_msg_stamp_sec(msg: Any) -> float:
    """Trích mốc thời gian `stamp` (giây) từ ROS Header hoặc đối tượng giả lập trong pytest."""
    if hasattr(msg, "stamp_sec") and getattr(msg, "stamp_sec") is not None:
        return sanitize_finite(float(getattr(msg, "stamp_sec")), 0.0)
    header = getattr(msg, "header", None)
    if header is None:
        return 0.0
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return 0.0
    sec = float(getattr(stamp, "sec", 0))
    nanosec = float(getattr(stamp, "nanosec", 0))
    return sanitize_finite(sec + nanosec * 1.0e-9, 0.0)


def densify_polyline(
    points: Sequence[Tuple[float, float]],
    spacing_m: float,
    closed: bool = False,
    max_gap_m: Optional[float] = None,
) -> List[Tuple[float, float]]:
    """
    Nội suy tuyến tính giữa các điểm liên tiếp sao cho khoảng cách <= `spacing_m`.

    Chuỗi 10–25 điểm từ Camera AI thưa hơn bề ngang thân tàu (0.32 m) nên phải làm dày
    trước khi đưa vào costmap, nếu không Smac có thể lách thân tàu qua khe giữa hai điểm.
    Bỏ qua điểm không hữu hạn. `closed=True` nối thêm cạnh cuối -> đầu.
    `max_gap_m`: cạnh dài hơn ngưỡng này KHÔNG nội suy (hai điểm coi như rời nhau) để một
    chuỗi lỗi/lẫn hai bên bờ không tạo bức tường ngang qua lòng kênh.
    """
    clean = [
        (float(p[0]), float(p[1]))
        for p in points
        if math.isfinite(float(p[0])) and math.isfinite(float(p[1]))
    ]
    if len(clean) <= 1:
        return list(clean)
    step = max(1.0e-3, float(spacing_m))
    out: List[Tuple[float, float]] = [clean[0]]
    seq = list(clean) + ([clean[0]] if closed and len(clean) >= 3 else [])
    for (x0, y0), (x1, y1) in zip(seq[:-1], seq[1:]):
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if max_gap_m is not None and seg_len > float(max_gap_m):
            out.append((x1, y1))
            continue
        n = max(1, int(math.ceil(seg_len / step)))
        for k in range(1, n + 1):
            t = float(k) / float(n)
            out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
    return out


def extrude_shadow_points(
    points: Sequence[Tuple[float, float]],
    origin_xy: Tuple[float, float],
    depth_m: float,
    step_m: float = 0.10,
) -> List[Tuple[float, float]]:
    """
    Sinh "bóng che" phía sau chuỗi điểm vật cản: từ mỗi điểm kéo dài theo hướng tia nhìn
    `origin -> điểm` thêm `depth_m` (không gồm chính điểm gốc). Camera chỉ thấy mép nước phía
    trước, độ dày thật của vật bị chính nó che khuất nên vùng sau đó không được coi là nước trống.
    """
    ox, oy = float(origin_xy[0]), float(origin_xy[1])
    depth = max(0.0, float(depth_m))
    step = max(1.0e-3, float(step_m))
    if depth <= 0.0:
        return []
    out: List[Tuple[float, float]] = []
    n_steps = max(1, int(math.ceil(depth / step)))
    for px, py in points:
        dx = float(px) - ox
        dy = float(py) - oy
        r = math.hypot(dx, dy)
        if r < 1.0e-6:
            continue
        ux, uy = dx / r, dy / r
        for k in range(1, n_steps + 1):
            d = min(depth, k * step)
            out.append((float(px) + d * ux, float(py) + d * uy))
    return out


class PerceptionBridgeCore:
    """
    Lõi xử lý tri nhận Camera AI Python thuần (không phụ thuộc NumPy hay rclpy):
      - Kiểm tra an toàn khẩn cấp (`person_alert == True` hoặc `STATUS_FAULT`) và lọc trễ `> 0.35s`.
      - Nội suy chính xác `pan_angle_rad` tại thời điểm chụp ảnh `header.stamp` từ lịch sử 50 Hz.
      - Trải điểm ngang vuông góc tia nhìn theo `width_plane_m` (bước `~0.06 m`; bán kính dự phòng
        `0.12 m` khi `not size_valid`) cho `CLASS_OBSTACLE` và `CLASS_TRASH` quá khổ (`> 0.18 m`).
      - Tích hợp điểm biên bờ U-Net `ShorelineContour` (`mask_valid == True`).
      - Duy trì lưới nhớ tạm thời `15.0 s` trên khung `odom` (`grid_cell_m = 0.10`), tự xóa ô
        quá hạn và chiếu ngược về `base_link` (`z = 0.10 m`) xuất `PointCloud2`.
    """

    def __init__(self, config: Optional[PerceptionBridgeConfig] = None) -> None:
        self.config: PerceptionBridgeConfig = (
            config if config is not None else PerceptionBridgeConfig()
        )
        self.temporal_memory: Dict[Tuple[int, int], Tuple[float, float, float]] = {}
        self.robot_pose_odom: Optional[Tuple[float, float, float]] = None
        self.latest_pan_rad: float = 0.0
        self.latest_is_pan_moving: bool = False
        self._mount_history: Deque[Tuple[float, float, bool]] = deque(
            maxlen=max(10, int(self.config.pan_history_max_len))
        )
        self.emergency_active: bool = False
        self.stale_rejected_count: int = 0
        # Thời gian nhớ riêng từng ô (bờ dài hơn vật cản) & tập ô "bóng che" chưa được đo thật
        self._entry_decay: Dict[Tuple[int, int], float] = {}
        self._shadow_keys: set = set()
        # Bản đồ quét theo góc (ô 10° trong base_link): lần cuối camera nhìn thấy hướng đó
        self._sector_seen: Dict[int, float] = {}

    # ------------------ Bản đồ quét theo góc (cổng an toàn đi lùi) ------------------

    SECTOR_DEG: float = 10.0

    def _sector_index(self, bearing_rad: float) -> int:
        deg = math.degrees(bearing_rad) % 360.0
        return int(deg // self.SECTOR_DEG) % int(round(360.0 / self.SECTOR_DEG))

    def _sector_center_rad(self, idx: int) -> float:
        return math.radians((idx + 0.5) * self.SECTOR_DEG)

    def record_view_coverage(self, pan_angle_rad: float, now_sec: float) -> None:
        """Ghi nhận các hướng (khung base_link) nằm trong HFOV của camera tại góc pan hiện tại."""
        half = 0.5 * float(self.config.camera_hfov_rad)
        n_sec = int(round(360.0 / self.SECTOR_DEG))
        for idx in range(n_sec):
            c = self._sector_center_rad(idx)
            dev = math.atan2(math.sin(c - float(pan_angle_rad)), math.cos(c - float(pan_angle_rad)))
            if abs(dev) <= half:
                self._sector_seen[idx] = sanitize_finite(now_sec, 0.0)

    def _rear_required_sectors(self) -> List[int]:
        n_sec = int(round(360.0 / self.SECTOR_DEG))
        dead = float(self.config.rear_dead_zone_half_rad)
        chk = float(self.config.rear_check_half_rad)
        req: List[int] = []
        for idx in range(n_sec):
            c = self._sector_center_rad(idx)
            dev = abs(math.atan2(math.sin(c - math.pi), math.cos(c - math.pi)))
            # Vùng mù ±12° ngay sau đuôi (servo chỉ xoay ±135°) không thể xác minh bằng camera
            if dead < dev <= chk:
                req.append(idx)
        return req

    def rear_clear(self, now_sec: float) -> bool:
        """True nếu toàn bộ vùng quan sát được phía sau đã được camera nhìn trong cửa sổ gần đây."""
        window = max(0.5, float(self.config.rear_verify_window_sec))
        t_now = sanitize_finite(now_sec, 0.0)
        for idx in self._rear_required_sectors():
            seen = self._sector_seen.get(idx)
            if seen is None or (t_now - seen) > window:
                return False
        return True

    def rear_unseen_side(self, now_sec: float) -> int:
        """+1: cần quay camera sang TRÁI-sau (pan +); -1: sang PHẢI-sau (pan -); 0: đã đủ."""
        window = max(0.5, float(self.config.rear_verify_window_sec))
        t_now = sanitize_finite(now_sec, 0.0)
        left_missing = 0
        right_missing = 0
        for idx in self._rear_required_sectors():
            seen = self._sector_seen.get(idx)
            if seen is None or (t_now - seen) > window:
                # bearing 90..180 deg là TRÁI-sau, 180..270 deg là PHẢI-sau
                if self._sector_center_rad(idx) < math.pi:
                    left_missing += 1
                else:
                    right_missing += 1
        if left_missing == 0 and right_missing == 0:
            return 0
        return 1 if left_missing >= right_missing else -1

    def update_odom_pose(self, x_odom: float, y_odom: float, yaw_odom: float) -> None:
        """Cập nhật tư thế tàu `(x, y, yaw)` trên khung `odom`."""
        self.robot_pose_odom = (
            sanitize_finite(x_odom, 0.0),
            sanitize_finite(y_odom, 0.0),
            sanitize_finite(yaw_odom, 0.0),
        )

    def record_mount_sample(
        self,
        timestamp_sec: float,
        pan_angle_rad: float,
        is_pan_moving: bool,
    ) -> None:
        """Lưu mẫu góc xoay 50 Hz để nội suy đúng góc camera tại `capture_stamp` của ảnh AI."""
        ts = sanitize_finite(timestamp_sec, 0.0)
        pan = sanitize_finite(pan_angle_rad, 0.0)
        moving = bool(is_pan_moving)
        self.latest_pan_rad = pan
        self.latest_is_pan_moving = moving
        if self._mount_history and ts < self._mount_history[-1][0]:
            self._mount_history.clear()
        self._mount_history.append((ts, pan, moving))

    def lookup_mount_at_stamp(self, stamp_sec: float) -> Tuple[float, bool]:
        """Nội suy tuyến tính `(pan_angle_rad, is_pan_moving)` tại thời điểm chụp `stamp_sec`."""
        if stamp_sec <= 0.0 or not self._mount_history:
            return (self.latest_pan_rad, self.latest_is_pan_moving)

        if stamp_sec <= self._mount_history[0][0]:
            _, pan0, mov0 = self._mount_history[0]
            return (pan0, mov0 or self.latest_is_pan_moving)

        if stamp_sec >= self._mount_history[-1][0]:
            _, pan1, mov1 = self._mount_history[-1]
            return (pan1, mov1 or self.latest_is_pan_moving)

        for idx in range(len(self._mount_history) - 1, 0, -1):
            t0, p0, m0 = self._mount_history[idx - 1]
            t1, p1, m1 = self._mount_history[idx]
            if t0 <= stamp_sec <= t1:
                span = t1 - t0
                if span <= 1.0e-9:
                    return (p1, m0 or m1 or self.latest_is_pan_moving)
                ratio = (stamp_sec - t0) / span
                interp_pan = p0 + ratio * (p1 - p0)
                return (interp_pan, m0 or m1 or self.latest_is_pan_moving)

        return (self.latest_pan_rad, self.latest_is_pan_moving)

    @staticmethod
    def spread_obstacle_lateral_points(
        x_m: float,
        y_m: float,
        width_plane_m: float,
        size_valid: bool,
        spacing_m: float = 0.06,
        fallback_radius_m: float = 0.12,
        max_width_m: float = 4.0,
    ) -> List[Tuple[float, float]]:
        """
        Trải đều chuỗi điểm ngang vuông góc với tia nhìn qua tâm vật cản `(x_m, y_m)`.

        - Nếu `size_valid == True` và `width_plane_m > 0`: trải trên toàn bộ bề rộng thực
          `[-width_plane_m / 2, +width_plane_m / 2]` với khoảng cách điểm `<= spacing_m` (`~0.06 m`).
        - Nếu `not size_valid` (VD hộp bao chạm mép ảnh): dùng bán kính dự phòng
          `fallback_radius_m = 0.12 m` (tổng bề rộng `0.24 m`).
        Giúp Nav2 Costmap thổi phồng (inflate) đúng kích thước vật lý thật của phao/trụ cầu/gỗ nổi!
        """
        cx = float(x_m)
        cy = float(y_m)
        if not (math.isfinite(cx) and math.isfinite(cy)):
            return []

        if bool(size_valid) and math.isfinite(float(width_plane_m)) and float(width_plane_m) > 0.0:
            eff_width = min(max(0.0, float(max_width_m)), float(width_plane_m))
        else:
            eff_width = 2.0 * max(0.0, float(fallback_radius_m))

        half_w = 0.5 * eff_width
        if half_w <= 1.0e-5:
            return [(cx, cy)]

        r = math.hypot(cx, cy)
        if r > 1.0e-6:
            ux = cx / r
            uy = cy / r
        else:
            ux = 1.0
            uy = 0.0

        # Vector đơn vị vuông góc tia nhìn (+trái trong hệ FLU)
        nx = -uy
        ny = ux

        step = max(1.0e-3, float(spacing_m))
        n_half = max(1, int(math.ceil(half_w / step)))
        pts: List[Tuple[float, float]] = []
        for k in range(-n_half, n_half + 1):
            offset = (float(k) / float(n_half)) * half_w
            pts.append((cx + offset * nx, cy + offset * ny))
        return pts

    def transform_point_to_odom(
        self,
        px: float,
        py: float,
        frame_id: str,
        pan_angle_rad: float,
    ) -> Optional[Tuple[float, float]]:
        """
        Biến đổi điểm phẳng `(px, py)` từ `msg.frame_id` (`camera_link`, `base_link`,
        `odom`, `map`) sang khung cố định cục bộ `odom`.
        """
        if not (math.isfinite(float(px)) and math.isfinite(float(py))):
            return None
        if self.robot_pose_odom is None:
            return None

        fid = str(frame_id or "camera_link").strip().lstrip("/")
        if fid in ("odom", "map"):
            return (float(px), float(py))
        if fid == "base_link":
            return base_to_map(float(px), float(py), self.robot_pose_odom)

        # Mặc định camera_link: xoay theo pan_angle_rad tại thời điểm chụp + tịnh tiến cam_x_mount_m=0.14
        xb, yb = camera_flu_to_base(
            float(px),
            float(py),
            pan_angle_rad,
            cam_x_mount_m=self.config.cam_x_mount_m,
            cam_y_mount_m=self.config.cam_y_mount_m,
        )
        return base_to_map(xb, yb, self.robot_pose_odom)

    def _insert_odom_point(
        self,
        wx: float,
        wy: float,
        seen_sec: float,
        decay_sec: Optional[float] = None,
        is_shadow: bool = False,
    ) -> bool:
        if self.robot_pose_odom is None:
            return False
        rx, ry, _ = self.robot_pose_odom
        dist = math.hypot(wx - rx, wy - ry)
        if dist < self.config.min_range_m or dist > self.config.max_range_m:
            return False
        cell = max(1.0e-3, float(self.config.grid_cell_m))
        key = (int(round(wx / cell)), int(round(wy / cell)))
        if is_shadow:
            # Điểm đo thật luôn ưu tiên hơn bóng che giả định trong cùng một ô
            if key in self.temporal_memory and key not in self._shadow_keys:
                return False
            self._shadow_keys.add(key)
        else:
            self._shadow_keys.discard(key)
        self.temporal_memory[key] = (wx, wy, seen_sec)
        if decay_sec is None:
            self._entry_decay.pop(key, None)
        else:
            self._entry_decay[key] = float(decay_sec)
        return True

    def _ingest_contour(
        self,
        contour: Any,
        frame_id: str,
        pan_at_capture: float,
        t_now: float,
    ) -> int:
        """Nội suy dày chuỗi điểm, đưa vào lưới nhớ odom (+ bóng che nếu là vật cản)."""
        ctype = int(getattr(contour, "contour_type", CONTOUR_SHORE))
        closed = bool(getattr(contour, "closed", False))
        raw_odom: List[Tuple[float, float]] = []
        for pt in getattr(contour, "boundary_points_m", ()):
            odom_pt = self.transform_point_to_odom(
                float(getattr(pt, "x", float("nan"))),
                float(getattr(pt, "y", float("nan"))),
                frame_id,
                pan_at_capture,
            )
            if odom_pt is not None:
                raw_odom.append(odom_pt)
        if not raw_odom:
            return 0

        dense = densify_polyline(
            raw_odom,
            self.config.contour_point_spacing_m,
            closed=closed,
            max_gap_m=self.config.contour_max_bridge_gap_m,
        )
        is_obstacle = ctype == CONTOUR_OBSTACLE
        decay = None
        if not is_obstacle and self.config.shore_decay_sec is not None:
            decay = float(self.config.shore_decay_sec)

        added = 0
        for wx, wy in dense:
            if self._insert_odom_point(wx, wy, t_now, decay_sec=decay):
                added += 1

        if is_obstacle and self.config.obstacle_shadow_enabled and self.robot_pose_odom is not None:
            rx, ry, ryaw = self.robot_pose_odom
            ox, oy = base_to_map(
                float(self.config.cam_x_mount_m),
                float(self.config.cam_y_mount_m),
                (rx, ry, ryaw),
            )
            for sx, sy in extrude_shadow_points(
                dense,
                (ox, oy),
                float(self.config.obstacle_shadow_depth_m),
                step_m=float(self.config.grid_cell_m),
            ):
                if self._insert_odom_point(sx, sy, t_now, is_shadow=True):
                    added += 1
        return added

    def ingest_env_state(self, msg: Any, now_sec: float) -> EnvIngestResult:
        """
        Xử lý bản tin `EnvironmentState` (`/usv/env_state`):
          1. Ưu tiên kiểm tra `person_alert` / `STATUS_FAULT` -> báo cắt vận tốc khẩn cấp.
          2. Loại bỏ bản tin trễ (`now_sec - stamp_sec > 0.35 s` khi `stamp_sec > 0`).
          3. Nếu `not is_pan_moving`: ghi nhận vật cản (trải điểm ngang theo `width_plane_m`),
             rác quá khổ (`width_plane_m > max_collectible_width_m`), và biên bờ U-Net vào
             lưới nhớ tạm thời `odom` 15.0 giây.
        """
        t_now = sanitize_finite(now_sec, 0.0)
        person_alert = bool(getattr(msg, "person_alert", False))
        sys_status = int(getattr(msg, "system_status", STATUS_RUNNING))

        if person_alert or sys_status == STATUS_FAULT:
            self.emergency_active = True
            return EnvIngestResult(
                accepted=False,
                emergency_stop=True,
                stale_rejected=False,
                pan_moving_skipped=False,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        self.emergency_active = False

        stamp_sec = extract_msg_stamp_sec(msg)
        if stamp_sec > 0.0 and (t_now - stamp_sec) > float(self.config.max_stale_age_sec):
            self.stale_rejected_count += 1
            return EnvIngestResult(
                accepted=False,
                emergency_stop=False,
                stale_rejected=True,
                pan_moving_skipped=False,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        if self.robot_pose_odom is None:
            return EnvIngestResult(
                accepted=False,
                emergency_stop=False,
                stale_rejected=False,
                pan_moving_skipped=False,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        pan_at_capture, moving_at_capture = self.lookup_mount_at_stamp(stamp_sec)
        if moving_at_capture:
            return EnvIngestResult(
                accepted=True,
                emergency_stop=False,
                stale_rejected=False,
                pan_moving_skipped=True,
                added_points_count=0,
                promoted_oversized_trash_count=0,
            )

        header = getattr(msg, "header", None)
        header_fid = getattr(header, "frame_id", "") if header is not None else ""
        frame_id = str(getattr(msg, "frame_id", "") or header_fid or "camera_link")

        added_count = 0
        promoted_trash = 0

        # A. Vật cản & rác quá khổ -> trải điểm ngang theo width_plane_m
        for obj in getattr(msg, "objects", ()):
            if not bool(getattr(obj, "range_valid", False)):
                continue
            cid = int(getattr(obj, "class_id", -1))
            size_valid = bool(getattr(obj, "size_valid", False))
            width_m = sanitize_finite(getattr(obj, "width_plane_m", 0.0), 0.0)

            is_obstacle = cid == CLASS_OBSTACLE
            is_oversized_trash = (
                cid == CLASS_TRASH
                and size_valid
                and width_m > float(self.config.max_collectible_width_m)
            )
            if not (is_obstacle or is_oversized_trash):
                continue

            if is_oversized_trash:
                promoted_trash += 1

            spread_pts = self.spread_obstacle_lateral_points(
                x_m=float(getattr(obj, "x_m", float("nan"))),
                y_m=float(getattr(obj, "y_m", float("nan"))),
                width_plane_m=width_m,
                size_valid=size_valid,
                spacing_m=self.config.lateral_point_spacing_m,
                fallback_radius_m=self.config.fallback_obstacle_radius_m,
                max_width_m=self.config.max_obstacle_width_m,
            )
            # Ghi từ tâm ra hai mép ngoài để hai ô rìa trái/phải luôn giữ đúng biên vật lý ±width/2
            mid = len(spread_pts) // 2
            ordered_pts = [spread_pts[mid]] if spread_pts else []
            for step_i in range(1, mid + 1):
                if mid - step_i >= 0:
                    ordered_pts.append(spread_pts[mid - step_i])
                if mid + step_i < len(spread_pts):
                    ordered_pts.append(spread_pts[mid + step_i])
            odom_spread: List[Tuple[float, float]] = []
            for sx, sy in ordered_pts:
                odom_pt = self.transform_point_to_odom(sx, sy, frame_id, pan_at_capture)
                if odom_pt is not None and self._insert_odom_point(odom_pt[0], odom_pt[1], t_now):
                    added_count += 1
                    odom_spread.append(odom_pt)

            if odom_spread and self.config.obstacle_shadow_enabled and self.robot_pose_odom is not None:
                rx, ry, ryaw = self.robot_pose_odom
                ox, oy = base_to_map(
                    float(self.config.cam_x_mount_m),
                    float(self.config.cam_y_mount_m),
                    (rx, ry, ryaw),
                )
                for sh_x, sh_y in extrude_shadow_points(
                    odom_spread,
                    (ox, oy),
                    float(self.config.obstacle_shadow_depth_m),
                    step_m=float(self.config.grid_cell_m),
                ):
                    if self._insert_odom_point(sh_x, sh_y, t_now, is_shadow=True):
                        added_count += 1

        # B. Đường biên bờ kè U-Net ShorelineContour (mask_valid == True)
        for contour in getattr(msg, "shorelines", ()):
            if not bool(getattr(contour, "mask_valid", False)):
                continue
            added_count += self._ingest_contour(contour, frame_id, pan_at_capture, t_now)

        # C. Ghi nhận các hướng camera vừa nhìn thấy (cho cổng an toàn khi đi lùi)
        self.record_view_coverage(pan_at_capture, t_now)

        return EnvIngestResult(
            accepted=True,
            emergency_stop=False,
            stale_rejected=False,
            pan_moving_skipped=False,
            added_points_count=added_count,
            promoted_oversized_trash_count=promoted_trash,
        )

    def prune_and_project_to_base(self, now_sec: float) -> List[Tuple[float, float, float]]:
        """
        Xóa các ô quá hạn `voxel_decay_sec` (`15.0 s`) và chiếu toàn bộ ô còn hiệu lực
        từ `odom` về khung `base_link` (`z = 0.10 m`) để phát `PointCloud2` lên `/camera_obstacles`.
        """
        t_now = sanitize_finite(now_sec, 0.0)
        decay_limit = max(0.1, float(self.config.voxel_decay_sec))

        expired_keys = [
            key
            for key, (_wx, _wy, seen_sec) in self.temporal_memory.items()
            if (t_now - seen_sec) > self._entry_decay.get(key, decay_limit)
        ]
        for key in expired_keys:
            del self.temporal_memory[key]
            self._entry_decay.pop(key, None)
            self._shadow_keys.discard(key)

        if self.robot_pose_odom is None:
            return []

        rx, ry, _ = self.robot_pose_odom
        keep_r2 = (float(self.config.max_range_m) + 2.0) ** 2
        z_m = float(self.config.obstacle_z_base_m)
        base_pts: List[Tuple[float, float, float]] = []

        for wx, wy, _seen_sec in self.temporal_memory.values():
            dx = wx - rx
            dy = wy - ry
            if dx * dx + dy * dy > keep_r2:
                continue
            xb, yb = map_to_base(wx, wy, self.robot_pose_odom)
            base_pts.append((xb, yb, z_m))

        return base_pts


# ============================================================================
# 4. ROS 2 NODE WRAPPER (CameraPanBridgeNode)
# ============================================================================


class CameraPanBridgeNode(Node):  # type: ignore[misc]
    """Node ROS 2 tích hợp Servo ST3215 (50 Hz) và Cầu nối Tri nhận Camera AI Thực (10 Hz)."""

    def __init__(self) -> None:
        if not RCLPY_AVAILABLE or not USV_INTERFACES_AVAILABLE:
            raise RuntimeError(
                "rclpy hoặc usv_interfaces chưa khả dụng trong môi trường Python hiện tại."
            )
        super().__init__("camera_pan_bridge")

        # --- Tham số phần cứng Servo ST3215 (hỗ trợ cả serial_port / pan_serial_port / port) ---
        self.declare_parameter("serial_port", "/dev/ttyUSB0")
        self.declare_parameter("pan_serial_port", "")
        self.declare_parameter("port", "")
        self.declare_parameter("baudrate", 1000000)
        self.declare_parameter("serial_timeout_sec", 0.005)
        self.declare_parameter("servo_id", 1)
        self.declare_parameter("servo_acc", 50)
        self.declare_parameter("invert_servo_dir", False)
        self.declare_parameter("force_dry_run", False)
        self.declare_parameter("max_pan_deg", 135.0)
        self.declare_parameter("max_pan_speed_rad_s", 2.4)
        self.declare_parameter("moving_omega_thresh_rad_s", 0.15)
        self.declare_parameter("mount_rate_hz", 50.0)

        # --- Tham số Bộ điều khiển cổ xoay 3 chế độ ---
        self.declare_parameter("enable_ibvs", True)
        self.declare_parameter("enable_standalone_sweep", True)
        self.declare_parameter("ibvs_ema_alpha", 0.35)
        self.declare_parameter("ibvs_deadband", 0.04)
        self.declare_parameter("ibvs_kp_rad_s", 1.50)
        self.declare_parameter("ibvs_kd_rad", 0.14)
        self.declare_parameter("ibvs_max_slew_rad_s", 1.80)
        self.declare_parameter("ibvs_target_timeout_sec", 0.50)
        self.declare_parameter("external_cmd_timeout_sec", 2.50)
        self.declare_parameter("sweep_step_deg", 45.0)
        self.declare_parameter("sweep_dwell_sec", 0.50)
        self.declare_parameter("min_trash_confidence", 0.45)

        # --- Tham số Cầu nối Tri nhận AI -> PointCloud2 (15s Temporal Memory) ---
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("camera_x_mount_m", 0.14)
        self.declare_parameter("camera_y_mount_m", 0.0)
        self.declare_parameter("camera_z_mount_m", 0.163)
        self.declare_parameter("max_stale_age_sec", 0.35)
        self.declare_parameter("max_collectible_width_m", 0.18)
        self.declare_parameter("lateral_point_spacing_m", 0.06)
        self.declare_parameter("fallback_obstacle_radius_m", 0.12)
        self.declare_parameter("min_range_m", 0.15)
        self.declare_parameter("max_range_m", 12.0)
        self.declare_parameter("voxel_decay_sec", 15.0)
        self.declare_parameter("grid_cell_m", 0.10)
        self.declare_parameter("obstacle_z_base_m", 0.10)
        self.declare_parameter("contour_point_spacing_m", 0.08)
        self.declare_parameter("shore_decay_sec", 60.0)
        self.declare_parameter("obstacle_shadow_enabled", True)
        self.declare_parameter("obstacle_shadow_depth_m", 0.60)
        self.declare_parameter("camera_hfov_deg", 66.0)
        self.declare_parameter("rear_verify_window_sec", 10.0)
        self.declare_parameter("reverse_request_timeout_sec", 1.0)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")

        pan_port_override = str(self.get_parameter("pan_serial_port").value).strip()
        port_override = str(self.get_parameter("port").value).strip()
        resolved_port = (
            pan_port_override
            or port_override
            or str(self.get_parameter("serial_port").value).strip()
        )

        max_pan_rad = math.radians(float(self.get_parameter("max_pan_deg").value))
        max_collect_w = float(self.get_parameter("max_collectible_width_m").value)

        driver_cfg = ST3215DriverConfig(
            port=resolved_port,
            baudrate=int(self.get_parameter("baudrate").value),
            timeout_sec=float(self.get_parameter("serial_timeout_sec").value),
            servo_id=int(self.get_parameter("servo_id").value),
            max_pan_rad=max_pan_rad,
            max_pan_speed_rad_s=float(self.get_parameter("max_pan_speed_rad_s").value),
            servo_acc=int(self.get_parameter("servo_acc").value),
            invert_servo_dir=bool(self.get_parameter("invert_servo_dir").value),
            moving_omega_thresh_rad_s=float(
                self.get_parameter("moving_omega_thresh_rad_s").value
            ),
            force_dry_run=bool(self.get_parameter("force_dry_run").value),
        )
        self.driver = ST3215Driver(config=driver_cfg)

        ctrl_cfg = PanControllerConfig(
            max_pan_rad=max_pan_rad,
            enable_ibvs=bool(self.get_parameter("enable_ibvs").value),
            ibvs_ema_alpha=float(self.get_parameter("ibvs_ema_alpha").value),
            ibvs_deadband=float(self.get_parameter("ibvs_deadband").value),
            ibvs_kp_rad_s=float(self.get_parameter("ibvs_kp_rad_s").value),
            ibvs_kd_rad=float(self.get_parameter("ibvs_kd_rad").value),
            ibvs_max_slew_rad_s=float(self.get_parameter("ibvs_max_slew_rad_s").value),
            ibvs_target_timeout_sec=float(self.get_parameter("ibvs_target_timeout_sec").value),
            min_trash_confidence=float(self.get_parameter("min_trash_confidence").value),
            max_collectible_width_m=max_collect_w,
            external_cmd_timeout_sec=float(
                self.get_parameter("external_cmd_timeout_sec").value
            ),
            enable_standalone_sweep=bool(self.get_parameter("enable_standalone_sweep").value),
            sweep_step_rad=math.radians(float(self.get_parameter("sweep_step_deg").value)),
            sweep_dwell_sec=float(self.get_parameter("sweep_dwell_sec").value),
        )
        self.pan_controller = PanControllerCore(config=ctrl_cfg)

        perc_cfg = PerceptionBridgeConfig(
            cam_x_mount_m=float(self.get_parameter("camera_x_mount_m").value),
            cam_y_mount_m=float(self.get_parameter("camera_y_mount_m").value),
            cam_z_mount_m=float(self.get_parameter("camera_z_mount_m").value),
            max_stale_age_sec=float(self.get_parameter("max_stale_age_sec").value),
            max_collectible_width_m=max_collect_w,
            lateral_point_spacing_m=float(self.get_parameter("lateral_point_spacing_m").value),
            fallback_obstacle_radius_m=float(
                self.get_parameter("fallback_obstacle_radius_m").value
            ),
            min_range_m=float(self.get_parameter("min_range_m").value),
            max_range_m=float(self.get_parameter("max_range_m").value),
            voxel_decay_sec=float(self.get_parameter("voxel_decay_sec").value),
            grid_cell_m=float(self.get_parameter("grid_cell_m").value),
            obstacle_z_base_m=float(self.get_parameter("obstacle_z_base_m").value),
            contour_point_spacing_m=float(self.get_parameter("contour_point_spacing_m").value),
            shore_decay_sec=float(self.get_parameter("shore_decay_sec").value),
            obstacle_shadow_enabled=bool(self.get_parameter("obstacle_shadow_enabled").value),
            obstacle_shadow_depth_m=float(self.get_parameter("obstacle_shadow_depth_m").value),
            camera_hfov_rad=math.radians(float(self.get_parameter("camera_hfov_deg").value)),
            rear_verify_window_sec=float(self.get_parameter("rear_verify_window_sec").value),
        )
        self.max_pan_rad = max_pan_rad
        self._reverse_req_timeout = float(self.get_parameter("reverse_request_timeout_sec").value)
        self._reverse_req_sec: Optional[float] = None
        self.perception = PerceptionBridgeCore(config=perc_cfg)

        mount_hz = max(10.0, float(self.get_parameter("mount_rate_hz").value))
        publish_hz = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self._mount_dt = 1.0 / mount_hz
        self._last_mount_tick_sec: Optional[float] = None
        cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)

        # --- Publishers ---
        self.mount_pub = self.create_publisher(
            MountPoseState, "/usv/camera_mount_state", 20
        )
        self.pc_pub = self.create_publisher(PointCloud2, "/camera_obstacles", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.rear_clear_pub = self.create_publisher(Bool, "/usv/rear_clear", 10)

        # --- Subscribers ---
        self.reverse_req_sub = self.create_subscription(
            Bool, "/usv/reverse_request", self._reverse_request_cb, 10
        )
        self.imu_sub = self.create_subscription(Imu, "/usv/imu/data", self._imu_cb, 20)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.pan_cmd_sub = self.create_subscription(
            Float32, "/usv/mission_pan_cmd", self._pan_cmd_cb, 10
        )
        self.mission_state_sub = self.create_subscription(
            String, "/usv/mission_state", self._mission_state_cb, 10
        )
        self.env_sub = self.create_subscription(
            EnvironmentState, "/usv/env_state", self._env_cb, 10
        )

        # --- Timers ---
        self.mount_timer = self.create_timer(self._mount_dt, self._mount_tick)
        self.pc_timer = self.create_timer(1.0 / publish_hz, self._obstacles_tick)

        mode_desc = (
            f"DRY-RUN (mô phỏng servo, không thấy {resolved_port})"
            if self.driver.dry_run
            else f"HARDWARE UART ({resolved_port} @ {driver_cfg.baudrate} bps, ID={driver_cfg.servo_id})"
        )
        self.get_logger().info(
            f"CameraPanBridge sẵn sàng [{mode_desc}]: pan=±{math.degrees(max_pan_rad):.0f}°, "
            f"mount={mount_hz:.0f}Hz, /camera_obstacles={publish_hz:.0f}Hz "
            f"(decay={perc_cfg.voxel_decay_sec:.1f}s, max_trash_w={max_collect_w:.2f}m)"
        )

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1.0e-9

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        self.pan_controller.update_imu_quaternion(q.x, q.y, q.z, q.w)

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        self.perception.update_odom_pose(p.x, p.y, yaw)

    def _pan_cmd_cb(self, msg: Float32) -> None:
        self.pan_controller.update_external_cmd(float(msg.data), self._now_sec())

    def _mission_state_cb(self, msg: String) -> None:
        self.pan_controller.update_mission_state(msg.data)

    def _publish_emergency_zero_twist(self) -> None:
        self.cmd_vel_pub.publish(Twist())

    def _reverse_request_cb(self, msg: Bool) -> None:
        self._reverse_req_sec = self._now_sec() if bool(msg.data) else None

    def _env_cb(self, msg: EnvironmentState) -> None:
        now_sec = self._now_sec()
        res = self.perception.ingest_env_state(msg, now_sec)
        if res.emergency_stop:
            self._publish_emergency_zero_twist()
            return
        if res.stale_rejected:
            return
        self.pan_controller.ingest_env_objects_for_ibvs(
            msg.objects,
            now_sec=now_sec,
            current_pan_rad=self.driver.present_pan_rad,
        )

    def _mount_tick(self) -> None:
        now_clock = self.get_clock().now()
        now_sec = float(now_clock.nanoseconds) * 1.0e-9
        if self._last_mount_tick_sec is None:
            dt = self._mount_dt
        else:
            raw_dt = now_sec - self._last_mount_tick_sec
            dt = raw_dt if 0.0 < raw_dt <= 0.25 else self._mount_dt
        self._last_mount_tick_sec = now_sec

        desired_pan, _mode = self.pan_controller.step(
            now_sec=now_sec,
            current_pan_rad=self.driver.present_pan_rad,
            is_pan_moving=self.driver.is_pan_moving,
        )
        # Khi guidance xin lùi mà phía sau chưa được nhìn: xoay camera sang bên chưa thấy
        # (trừ lúc mission_manager đang quét 360° có quyền tuyệt đối).
        if (
            self._reverse_req_sec is not None
            and (now_sec - self._reverse_req_sec) <= self._reverse_req_timeout
            and self.pan_controller.mission_state != STATE_SCAN_360
        ):
            side = self.perception.rear_unseen_side(now_sec)
            if side != 0:
                desired_pan = float(side) * self.max_pan_rad
        self.driver.set_goal_angle_rad(desired_pan)
        servo_state = self.driver.step(dt)
        self.perception.record_mount_sample(
            timestamp_sec=now_sec,
            pan_angle_rad=servo_state.pan_angle_rad,
            is_pan_moving=servo_state.is_pan_moving,
        )

        mount_msg = MountPoseState()
        mount_msg.header.stamp = now_clock.to_msg()
        mount_msg.header.frame_id = "camera_link"
        mount_msg.roll_rad = float(self.pan_controller.roll_rad)
        mount_msg.pitch_rad = float(self.pan_controller.pitch_rad)
        mount_msg.pan_angle_rad = float(servo_state.pan_angle_rad)
        mount_msg.is_pan_moving = bool(servo_state.is_pan_moving)
        self.mount_pub.publish(mount_msg)

    def _pack_pointcloud2(self, pts: Sequence[Tuple[float, float, float]]) -> PointCloud2:
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "base_link"

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        point_step = 12
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(pts)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = point_step
        msg.row_step = point_step * len(pts)
        msg.is_dense = True
        msg.data = pack_pointcloud2_bytes(pts)
        return msg

    def _obstacles_tick(self) -> None:
        if self.perception.robot_pose_odom is None:
            return
        now_sec = self._now_sec()
        active_pts = self.perception.prune_and_project_to_base(now_sec)
        self.pc_pub.publish(self._pack_pointcloud2(active_pts))
        self.rear_clear_pub.publish(Bool(data=bool(self.perception.rear_clear(now_sec))))

    def destroy_node(self) -> bool:
        self.driver.close()
        return super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    if not RCLPY_AVAILABLE:
        raise RuntimeError("Không thể khởi chạy CameraPanBridgeNode vì thiếu rclpy.")
    rclpy.init(args=args)
    node = CameraPanBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
