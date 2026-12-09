"""単軸受信デコード（PROTO-RS06-001 / PROTO-C620-001）。送信機能なし。"""
import math
import struct
from dataclasses import dataclass


@dataclass(frozen=True)
class BenchSelection:
    motor: str
    motor_id: int
    host_id: int | None = None
    speed_range: float | None = None
    report_type: int | None = None

    def __post_init__(self):
        if self.motor == "c620":
            valid = (1 <= self.motor_id <= 4 and self.host_id is None
                     and self.speed_range is None and self.report_type is None)
        elif self.motor == "rs06":
            valid = (1 <= self.motor_id <= 255 and self.host_id is not None
                     and 0 <= self.host_id <= 255 and self.host_id != self.motor_id
                     and self.speed_range in (None, 15, 50)
                     and self.report_type in (None, 2, 24))
        else:
            valid = False
        if not valid:
            raise ValueError("invalid single-motor selection")

    @classmethod
    def from_strings(cls, motor, motor_id, host_id="", speed_range="", report_type=""):
        if motor == "off":
            if any((motor_id, host_id, speed_range, report_type)):
                raise ValueError("bench arguments require a selected motor")
            return None
        return cls(motor, int(motor_id, 0), int(host_id, 0) if host_id else None,
                   float(speed_range) if speed_range else None, int(report_type) if report_type else None)

    def filters(self):
        # SocketCANのEFF/RTRも照合。Type2/24のmode/fault領域だけをマスク外とする。
        if self.motor == "c620":
            return f"{0x200 + self.motor_id:03X}:DFFFFFFF,#000001C5"
        types = (self.report_type,) if self.report_type else (2, 24)
        return ",".join(f"{(kind << 24) | (self.motor_id << 8) | self.host_id:08X}:DF00FFFF"
                        for kind in types) + ",#000001C5"


def decode_feedback(can_id, extended, data, motor, motor_id, host_id=None,
                    rs06_speed_range=None, report_type=None):
    """既知の受信形式だけを換算。C620電流は生値、RS06速度は版確認まで空欄。"""
    if len(data) != 8 or not 0 <= can_id <= (0x1FFFFFFF if extended else 0x7FF):
        return None
    row = dict(can_id=f"{can_id:08X}" if extended else f"{can_id:03X}",
               data_hex=data.hex().upper(), motor_id=motor_id)
    if motor == "c620":
        if extended or can_id != 0x200 + motor_id:
            return None
        angle, speed, current, temp, _ = struct.unpack(">HhhBB", data)
        if angle >= 8192:
            return None
        row.update(angle_raw=angle, velocity_raw=speed, effort_raw=current,
                   temperature_raw=temp, angle_rad=angle * math.tau / 8192,
                   velocity_rad_s=speed * math.tau / 60, temperature_c=temp)
    elif motor == "rs06":
        if not extended or can_id > 0x1FFFFFFF:
            return None
        kind = can_id >> 24
        mode = (can_id >> 22) & 3
        if (kind not in (2, 24) or (report_type is not None and kind != report_type)
                or mode == 3 or ((can_id >> 8) & 255) != motor_id or (can_id & 255) != host_id):
            return None
        angle, speed, torque, temp = struct.unpack(">HHHH", data)
        row.update(host_id=host_id, report_type=kind, mode=mode,
                   fault_bits=(can_id >> 16) & 63, angle_raw=angle,
                   velocity_raw=speed, effort_raw=torque, temperature_raw=temp,
                   angle_rad=(angle / 65535 * 2 - 1) * 4 * math.pi,
                   effort_nm=(torque / 65535 * 2 - 1) * 36,
                   temperature_c=temp / 10)
        if rs06_speed_range is not None:
            row["velocity_rad_s"] = (speed / 65535 * 2 - 1) * rs06_speed_range
    else:
        raise ValueError("unknown motor")
    return row
