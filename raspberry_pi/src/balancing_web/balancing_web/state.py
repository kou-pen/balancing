"""ROS発行時刻とローカル到着時刻を区別する表示専用キャッシュ。"""
import math
import threading
import time

# BOARD-PI-001 / PROTO-PWR-001 / PROTO-REMOTE-001
# 初期監視値。CANノードの既定値に合わせるが、安全条件として使用しない。
STATUS_LIMIT_US = 500_000
OBSERVATION_LIMIT_US = 250_000
STREAM_LIMIT_US = 1_000_000

STATUS_FIELDS = {
    "power": ("state", "flags", "fault_bits", "sequence", "request_pending"),
    "robot": ("state", "source", "flags", "fault_bits", "validity", "request_pending"),
}
OBSERVATION_FIELDS = {
    "attitude": ("pitch_rad", "roll_rad"),
    "attitude_rate": ("pitch_rad_s", "roll_rad_s"),
    "yaw_rate": ("yaw_rad_s",),
    "chassis": ("position_m", "velocity_mps"),
    "wheel_state": ("left_rad_s", "right_rad_s"),
    "leg_left": ("length_m", "angle_rad"),
    "leg_right": ("length_m", "angle_rad"),
    "control_target": ("velocity_mps", "yaw_rate_rad_s"),
}


class MonitorState:
    """単一ROS executorから更新、HTTPスレッドへ整合したコピーを渡す。"""

    def __init__(self, wall=time.time_ns, steady=time.monotonic_ns, *,
                 status_limit_us=STATUS_LIMIT_US, observation_limit_us=OBSERVATION_LIMIT_US):
        if not all(type(v) is int and 1000 <= v <= 60_000_000
                   for v in (status_limit_us, observation_limit_us)):
            raise ValueError("display age limits must be 1..60000 ms")
        self._status_limit_us = status_limit_us
        self._observation_limit_us = observation_limit_us
        self._wall = wall
        self._steady = steady
        self._lock = threading.Lock()
        self._samples = {}
        self._boundary, self._last_steady = self._read_clock()
        self._last_wall = self._boundary

    def _read_clock(self):
        # 単調時計で壁時計を挟み、採取中のプリエンプションによるずれを最小化する。
        for i in range(3):
            before = self._steady()
            wall = self._wall()
            after = self._steady()
            if 0 <= after - before <= 1_000_000 or i == 2:
                return wall, before + (after - before) // 2

    def _clock(self):
        # 大きな時計補正で古い発行stampを若返らせない。期限計算は単調時計。
        wall, steady = self._read_clock()
        if (wall < self._last_wall or steady < self._last_steady or
                abs((wall - self._last_wall) - (steady - self._last_steady)) > 20_000_000):
            self._boundary = wall
            # 時計区間が変わっても最後の値を診断用に残す。
            for sample in self._samples.values():
                sample["fresh"] = False
                sample["stamp_ns"] = 0
        self._last_wall, self._last_steady = wall, steady
        return wall, steady

    def update(self, key, message):
        """未知/不正/古い発行を無視。fresh=falseは正常値へ昇格させない。"""
        is_status = key in STATUS_FIELDS
        fields = STATUS_FIELDS.get(key) if is_status else OBSERVATION_FIELDS[key]
        with self._lock:
            wall, steady = self._clock()
            stamp = message.stamp
            if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
                return
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            previous = self._samples.get(key)
            if (stamp_ns <= self._boundary or stamp_ns > wall or
                    (previous is not None and stamp_ns <= previous["stamp_ns"])):
                return
            limit = self._status_limit_us if is_status else self._observation_limit_us
            stream_limit_us = max(STREAM_LIMIT_US, limit)
            transit_us = (wall - stamp_ns + 999) // 1000
            if transit_us >= stream_limit_us:
                return
            has_sample = bool(message.has_sample) if is_status else True
            fresh = bool(message.fresh) if is_status else True
            values = {field: getattr(message, field) for field in fields} if has_sample else {}
            if is_status and has_sample:
                if values["state"] not in range(4) or (key == "robot" and values["source"] not in (0, 1)):
                    fresh = False
            if not is_status and not all(math.isfinite(v) for v in values.values()):
                # 不正な観測を直前の正常な表示で隠さず失効させる。
                fresh = False
                values = {}
            self._samples[key] = {
                "stamp_ns": stamp_ns, "arrival_ns": steady, "transit_us": transit_us,
                "age_us": int(message.sample_age_us) + transit_us if has_sample else None,
                "has_sample": has_sample, "fresh": fresh, "values": values,
            }

    def snapshot(self):
        """発行停止でもfreshを保持しない。JSONにNaNや未観測の仮の0を出さない。"""
        with self._lock:
            _, now = self._clock()
            result = {}
            for key in (*STATUS_FIELDS, *OBSERVATION_FIELDS):
                sample = self._samples.get(key)
                if sample is None:
                    result[key] = {"quality": "unknown", "age_ms": None, "remaining_ms": 0, "values": {}}
                    continue
                elapsed_us = max(0, (now - sample["arrival_ns"] + 999) // 1000)
                age_us = None if sample["age_us"] is None else sample["age_us"] + elapsed_us
                limit = self._status_limit_us if key in STATUS_FIELDS else self._observation_limit_us
                stream_limit_us = max(STREAM_LIMIT_US, limit)
                stream_age_us = sample["transit_us"] + elapsed_us
                if not sample["has_sample"]:
                    quality = "unknown"
                elif stream_age_us >= stream_limit_us or not sample["fresh"] or age_us >= limit:
                    quality = "stale"
                else:
                    quality = "fresh"
                result[key] = {
                    "quality": quality,
                    "age_ms": None if age_us is None else round(age_us / 1000, 1),
                    "remaining_ms": min(limit - age_us, stream_limit_us - stream_age_us) // 1000
                    if quality == "fresh" else 0,
                    "values": dict(sample["values"]),
                }
            return result
