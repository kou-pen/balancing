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

    def _expire(self):
        if self._clock() >= self._deadline:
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

    def release(self, session):
        with self._lock:
            self._expire()
            if self._session is None or session != self._session:
                raise ValueError("expired session")
            self._session = None
            self._value = None

    def snapshot(self):
        with self._lock:
            self._expire()
            return {"enabled": True, "active": self._session is not None,
                    "value": dict(self._value) if self._value is not None else None}
