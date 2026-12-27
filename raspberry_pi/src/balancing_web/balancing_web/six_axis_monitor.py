"""6軸受信監視。CAN1/2の由来を保持し、既存単軸キャッシュを共用する。"""
from dataclasses import dataclass
import threading
from .motor_feedback import BenchSelection
from .bench_monitor import BenchMonitorState

LEG_NAMES = ("left_a", "left_b", "right_a", "right_b")
WHEEL_NAMES = ("left_wheel", "right_wheel")


@dataclass(frozen=True)
class SixAxisSelection:
    legs: tuple
    wheels: tuple

    @classmethod
    def from_strings(cls, motor_ids, host_id, speed_ranges=""):
        # 4脚の並びは既存の6軸ログと同じ。車輪は製品CAN2の固定ID1/2。
        ids = tuple(int(v, 0) for v in motor_ids.split(","))
        if len(ids) != 4 or len(set(ids)) != 4:
            raise ValueError("four distinct RS06 motor IDs required")
        host = int(host_id, 0)
        ranges = tuple(float(v) if v else None for v in speed_ranges.split(",")) if speed_ranges else (None,) * 4
        if len(ranges) != 4:
            raise ValueError("four RS06 speed ranges or empty required")
        return cls(tuple(BenchSelection("rs06", i, host, r) for i, r in zip(ids, ranges)),
                   (BenchSelection("c620", 1), BenchSelection("c620", 2)))

    def axes(self, bus):
        if bus == 1:
            return tuple(zip(LEG_NAMES, self.legs))
        if bus == 2:
            return tuple(zip(WHEEL_NAMES, self.wheels))
        raise ValueError("unknown bench bus")

    def filters(self, bus):
        # 各軸の既存カーネルフィルタを結合。CANエラーマスクは1回だけ付与。
        return ",".join(s.filters().split(",#")[0] for _, s in self.axes(bus)) + ",#000001C5"


class SixAxisMonitorState:
    def __init__(self, selection, *, max_age_ms=250, **clocks):
        self.selection = selection
        self._lock = threading.Lock()
        self._states = {bus: {name: BenchMonitorState(s, max_age_ms=max_age_ms, **clocks)
                             for name, s in selection.axes(bus)} for bus in (1, 2)}

    def update(self, bus, frame):
        # 別バスの同じIDやCAN errorを混同しない。各軸の時刻・失効も独立。
        with self._lock:
            for state in self._states[bus].values():
                state.update(frame)

    def snapshot(self):
        # HTTP取得中にROSコールバックで軸が部分更新されないよう保護する。
        # 同時刻計測・物理停止・全軸安全成立を意味しない。
        with self._lock:
            axes = {name: dict(bus=bus, **state.snapshot())
                    for bus, states in self._states.items() for name, state in states.items()}
            return dict(axes=axes, fresh_count=sum(s["quality"] == "fresh" for s in axes.values()))
