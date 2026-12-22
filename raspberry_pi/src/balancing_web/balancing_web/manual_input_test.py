"""BOARD-PI-001: Web手動入力のセッション。ROS送信は呼出側が明示的に接続する。"""
import math
import secrets
import threading
import time
from dataclasses import dataclass


class ManualInputTest:
    """単一の試験セッションで入力・解放・途絶の表示を検証する。"""

    def __init__(self, clock=time.monotonic, *, session_timeout=.25, pending_age=.1, require_neutral=False, nonzero_allowed=None):
        self._session_timeout = session_timeout
        self._pending_age = pending_age
        self._require_neutral = require_neutral
        self._nonzero_allowed = nonzero_allowed
        self._clock = clock
        self._lock = threading.Lock()
        self._session = None
        self._deadline = 0
        self._sequence = 0
        self._value = None
        self._pending = None

    def _expire(self):
        if self._session is not None and self._clock() >= self._deadline:
            self._finish_session()

    def _finish_session(self):
        # 既に入力を受理したセッションの終了では、新規ゼロを一回だけ用意。
        # UI試験用であり、送達保証・物理停止の代用ではない。
        self._pending = (self._clock(), time.time_ns(), 0.0, 0.0) if self._value is not None else None
        self._session = None
        self._value = None

    def open(self):
        with self._lock:
            self._expire()
            if self._session is not None:
                raise ValueError("test session already active")
            self._session = secrets.token_urlsafe(24)
            self._deadline = self._clock() + self._session_timeout
            self._sequence = 0
            self._value = None
            self._pending = None
            return self._session

    def update(self, session, sequence, forward, turn):
        # 正規化されたUI値のみ。物理単位や機体の速度上限へ変換しない。
        if (type(sequence) is not int or not 1 <= sequence <= 2147483647 or
                any(type(v) not in (int, float) or not -1 <= v <= 1 or not math.isfinite(v)
                    for v in (forward, turn))):
            raise ValueError("invalid test input")
        with self._lock:
            self._expire()
            if self._session is None or session != self._session or sequence <= self._sequence:
                raise ValueError("expired session or old sequence")
            # 実機セッションは新規中立入力から始める。旧セッションを再生しない。
            if self._require_neutral and self._sequence == 0 and (forward != 0 or turn != 0):
                raise ValueError("new session requires neutral input")
            if (forward != 0 or turn != 0) and self._nonzero_allowed is not None and not self._nonzero_allowed():
                self._finish_session()
                raise ValueError("motion state unavailable; release and start a new session")
            self._sequence = sequence
            self._deadline = self._clock() + self._session_timeout
            self._value = {"forward": forward, "turn": turn, "sequence": sequence}
            # HTTP受理時刻を保持する。後段タイマーで新規時刻に置き換えない。
            self._pending = (self._clock(), time.time_ns(), float(forward), float(turn))

    def release(self, session):
        with self._lock:
            self._expire()
            if self._session is None or session != self._session:
                raise ValueError("expired session")
            self._finish_session()

    def cancel(self):
        """明示停止・操作元切替で旧セッションを無効にする。"""
        with self._lock:
            self._expire()
            if self._session is not None:
                self._finish_session()

    def publish_pending(self, publish):
        """最新値またはセッション終了時のゼロを一度だけ渡す。"""
        with self._lock:
            self._expire()
            # ROS状態が変化した後に旧非ゼロを配送しない。C++側も独立に再検査する。
            if (self._session is not None and self._value is not None and
                    (self._value["forward"] != 0 or self._value["turn"] != 0) and
                    self._nonzero_allowed is not None and not self._nonzero_allowed()):
                self._finish_session()
            pending, self._pending = self._pending, None
            if pending is not None and 0 <= self._clock() - pending[0] < self._pending_age:
                # release/updateと同じlockで順序を確定。callbackはROS publishのみ。
                publish(*pending[1:])

    def snapshot(self):
        with self._lock:
            self._expire()
            return {"enabled": True, "active": self._session is not None,
                    "value": dict(self._value) if self._value is not None else None}


@dataclass(frozen=True)
class PhysicalMotionLimits:
    """認定済み起動設定だけを用いる。人工試験の倍率を実機既定値にしない。"""
    speed_mps: float
    yaw_rad_s: float
    age_ms: int

    def __post_init__(self):
        # C++側のMotionCandidateと同じfloat32表現範囲。ゼロ・NaN・無限大は拒否。
        if (type(self.age_ms) is not int or not 1 <= self.age_ms <= 60000 or
                any(type(v) not in (int, float) or not math.isfinite(v) or
                    not 0 < v <= 3.4028234663852886e38 for v in (self.speed_mps, self.yaw_rad_s))):
            raise ValueError("physical motion requires explicit finite positive limits and age")

    def scale(self, forward, turn):
        return forward * self.speed_mps, turn * self.yaw_rad_s

    def input_session(self, nonzero_allowed, clock=time.monotonic):
        # 既存Web側の期限を拡大しない。認定通信期限が短ければその範囲へ縮める。
        age = self.age_ms / 1000
        return ManualInputTest(clock, session_timeout=min(.25, age), pending_age=min(.1, age),
                               require_neutral=True, nonzero_allowed=nonzero_allowed)
