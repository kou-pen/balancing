"""単軸受信監視。受信stampと単調時計で表示鮮度を判定。安全判定には使わない。"""
import threading
import time
from dataclasses import asdict

from .motor_feedback import decode_feedback


class BenchMonitorState:
    def __init__(self, selection, wall=time.time_ns, steady=time.monotonic_ns, *, max_age_ms=250):
        self.selection = selection
        self._wall, self._steady = wall, steady
        self._limit = max_age_ms * 1_000_000
        self._lock = threading.Lock()
        self._boundary = self._last_wall = wall()
        self._last_steady = steady()
        self._sample = None
        self._stamp = None
        self._arrival = None
        self._age = None
        self._interval = None
        self._count = 0

    def _clock(self):
        wall, steady = self._wall(), self._steady()
        # 時計が飛んだ区間や逆行した区間では直前の値をfreshへ戻さない。
        if (wall < self._last_wall or steady < self._last_steady or
                abs((wall - self._last_wall) - (steady - self._last_steady)) > 20_000_000):
            self._invalidate(wall)
        self._last_wall, self._last_steady = wall, steady
        return wall, steady

    def _invalidate(self, wall):
        self._boundary = wall
        self._stamp = self._arrival = self._age = self._interval = None
        self._sample = None
        self._count = 0

    def update(self, frame):
        with self._lock:
            wall, steady = self._clock()
            if frame.is_error:
                self._invalidate(wall)
                return
            if frame.is_rtr or frame.dlc != 8:
                return
            s = self.selection
            values = decode_feedback(frame.id, frame.is_extended, bytes(frame.data),
                                     s.motor, s.motor_id, s.host_id, s.speed_range, s.report_type)
            if values is None:
                return
            stamp = frame.header.stamp
            if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
                return
            ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if (ns <= self._boundary or ns > wall or wall - ns >= self._limit
                    or (self._stamp is not None and ns <= self._stamp)):
                return
            # Type2/24を混在させても個別周期とはみなさない。表示には選択条件を併記。
            self._interval = (ns - self._stamp) / 1_000_000 if self._stamp is not None else None
            self._stamp, self._arrival, self._age = ns, steady, wall - ns
            self._sample = values
            self._count += 1

    def snapshot(self):
        with self._lock:
            _, steady = self._clock()
            age = None if self._arrival is None else self._age + max(0, steady - self._arrival)
            fresh = age is not None and age < self._limit
            return dict(selection=asdict(self.selection), quality="fresh" if fresh else
                        ("stale" if age is not None else "unknown"),
                        age_ms=age / 1_000_000 if age is not None else None,
                        remaining_ms=(self._limit - age) / 1_000_000 if fresh else 0,
                        count=self._count, interval_ms=self._interval if fresh else None,
                        values=dict(self._sample) if fresh else {})
