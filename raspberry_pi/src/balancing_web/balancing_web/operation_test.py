"""BOARD-PI-001: 明示操作の試験用ROSクライアント。CAN/速度publisherなし。"""
import threading
import time
from collections import deque

from balancing_interfaces.srv import Operate
from balancing_interfaces.msg import OperationResult
from rclpy.qos import QoSProfile

STOP = {Operate.Request.POWER_OFF, Operate.Request.DISARM, Operate.Request.EMERGENCY_STOP}


class OperationTest:
    """HTTP受付とROS executorを分離。操作は一回のみ、期限超過は不明扱い。"""

    def __init__(self, node):
        self._lock = threading.Lock()
        self._client = node.create_client(Operate, "robot/operate")
        self._sub = node.create_subscription(OperationResult, "robot/operation_result",
                                             self._result, QoSProfile(depth=16))
        self._timer = node.create_timer(.02, self._tick)
        self._ready = False
        self._ready_at = 0
        self._next = 1
        self._rows = {}
        self._queue = deque()
        self._futures = {}
        # 終端がサービス応答より先に到着する場合に限り、短時間保持する。
        self._early = deque(maxlen=32)
        self._seen = set()

    def snapshot(self):
        with self._lock:
            return {"enabled": True, "ready": self._ready and time.monotonic()-self._ready_at < .25,
                    "operations": [dict(row) for row in self._rows.values()]}

    def submit(self, operation, source):
        q = Operate.Request
        if (type(operation) is not int or type(source) is not int or
                operation not in range(q.POWER_ON, q.EMERGENCY_STOP+1) or
                source not in (0, 1) or (operation != q.SELECT_SOURCE and source != 0)):
            raise ValueError("invalid operation or source")
        with self._lock:
            if not self._ready or time.monotonic()-self._ready_at >= .25:
                raise ValueError("test service unavailable")
            if operation not in STOP and any(r["phase"] in ("queued","calling","submitted")
                                             for r in self._rows.values()):
                raise ValueError("operation in progress")
            # 停止は未送信の非停止操作だけを取り消す。異なる停止要求は
            # 互いに代替できない（DISARMは電源遮断やESTOPの代わりではない）。
            # 送信済み要求の取消しはC++側に委ねる。
            if operation in STOP:
                for key in list(self._queue):
                    if self._rows[key]["operation"] not in STOP:
                        self._rows[key]["phase"] = "cancelled_local"
                        self._queue.remove(key)
            if len(self._futures) + len(self._queue) >= 8:
                raise ValueError("too many unresolved service calls")
            while len(self._rows) >= 32:
                old = next((k for k,r in self._rows.items()
                            if r["phase"] not in ("queued","calling","submitted")), None)
                if old is None:
                    raise ValueError("operation history full")
                del self._rows[old]
            key = self._next
            self._next += 1
            self._rows[key] = {"id":key,"operation":operation,"source":source,"phase":"queued",
                               "request_id":None,"completion":None,"wire_result":None,
                               "detail":"local HTTP acceptance only","at":time.monotonic(),
                               "sent_wall_ns":None}
            # 未送信のESTOPを通常停止より先に引き渡す。
            if operation == q.EMERGENCY_STOP:
                self._queue.appendleft(key)
            else:
                self._queue.append(key)
            return key

    def _apply(self, row, event):
        if (row["phase"] != "submitted" or time.monotonic()-row["at"] >= 2 or
                row["request_id"] != event[1] or row["operation"] != event[0]):
            return False
        if event[4] <= row["sent_wall_ns"]:
            return False
        row["phase"] = "completed"
        row["completion"] = event[2]
        row["wire_result"] = event[3] if event[2] == OperationResult.MATCHED else None
        row["detail"] = "terminal notification; not actual robot state"
        return True

    def _result(self, m):
        stamp = m.stamp.sec*10**9 + m.stamp.nanosec
        now = time.time_ns()
        if stamp <= 0 or stamp > now or now-stamp >= 2_000_000_000:
            return
        if m.completion not in (1,2,3,4) or (m.completion == 1 and m.wire_result not in range(6)):
            return
        event = (m.operation,m.request_id,m.completion,m.wire_result,stamp)
        with self._lock:
            matches = [r for r in self._rows.values() if r["phase"] == "submitted"
                       and r["operation"] == event[0] and r["request_id"] == event[1]]
            if len(matches) == 1:
                self._apply(matches[0], event)
            elif any(r["phase"] == "calling" and r["operation"] == event[0] for r in self._rows.values()):
                self._early.append(event)

    def _tick(self):
        with self._lock:
            now = time.monotonic()
            self._ready = self._client.service_is_ready()
            self._ready_at = now
            # 先に応答を処理。タイムアウト後の応答で状態を復活させない。
            for key, future in list(self._futures.items()):
                row = self._rows[key]
                if now-row["at"] >= 2:
                    self._client.remove_pending_request(future)
                    row.update(phase="unknown",detail="service response timeout; no retry")
                    del self._futures[key]
                    continue
                if not future.done():
                    continue
                del self._futures[key]
                try:
                    res = future.result()
                    row["detail"] = res.detail
                    if res.submission == Operate.Response.REJECTED:
                        row["phase"] = "rejected"
                    elif res.submission == Operate.Response.SUBMITTED_UNTRACKED:
                        row["phase"] = "untracked"
                    elif res.submission == Operate.Response.SUBMITTED:
                        pair = (row["operation"],res.request_id)
                        row["request_id"] = res.request_id
                        if pair in self._seen:
                            row.update(phase="unknown",detail="request number reused; restart ambiguity")
                        else:
                            self._seen.add(pair)
                            row.update(phase="submitted",at=now)
                            for event in self._early:
                                if self._apply(row,event):
                                    break
                    else:
                        row.update(phase="unknown",detail="invalid response")
                except Exception:
                    row.update(phase="unknown",detail="service error; no retry")
            for row in self._rows.values():
                if row["phase"] == "submitted" and now-row["at"] >= 2:
                    row.update(phase="unknown",detail="terminal result not received; no retry")
            while self._queue:
                key = self._queue.popleft()
                row = self._rows[key]
                if now-row["at"] >= .25 or not self._ready:
                    row.update(phase="cancelled_local",detail="expired before service dispatch")
                    continue
                try:
                    row.update(phase="calling",at=now,sent_wall_ns=time.time_ns())
                    self._futures[key] = self._client.call_async(Operate.Request(
                        operation=row["operation"], source=row["source"]))
                except Exception:
                    row.update(phase="unknown",detail="dispatch error; no retry")
