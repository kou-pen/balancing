"""BOARD-PI-001: Web手動入力のUI試験用キャッシュ。ROS送信を一切行わない。"""
import math
import secrets
import threading
import time


class ManualInputTest:
    """単一の試験セッションで入力・解放・途絶の表示を検証する。"""

    def __init__(self, clock=time.monotonic):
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
            self._deadline = self._clock() + .25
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
            self._sequence = sequence
            self._deadline = self._clock() + .25
            self._value = {"forward": forward, "turn": turn, "sequence": sequence}
            # HTTP受理時刻を保持する。後段タイマーで新規時刻に置き換えない。
            self._pending = (self._clock(), time.time_ns(), float(forward), float(turn))

    def release(self, session):
        with self._lock:
            self._expire()
            if self._session is None or session != self._session:
                raise ValueError("expired session")
            self._finish_session()

    def publish_pending(self, publish):
        """人工試験用の最新値またはセッション終了時のゼロを一度だけ渡す。"""
        with self._lock:
            self._expire()
            pending, self._pending = self._pending, None
            if pending is not None and 0 <= self._clock() - pending[0] < .1:
                # release/updateと同じlockで順序を確定。callbackはROS publishのみ。
                publish(*pending[1:])

    def snapshot(self):
        with self._lock:
            self._expire()
            return {"enabled": True, "active": self._session is not None,
                    "value": dict(self._value) if self._value is not None else None}
