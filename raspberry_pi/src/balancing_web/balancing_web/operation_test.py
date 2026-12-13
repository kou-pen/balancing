"""BOARD-PI-001: 明示操作のROSクライアント。CAN/速度publisherなし。"""
import threading
import time
import uuid
from collections import deque

from balancing_interfaces.srv import Operate
from balancing_interfaces.msg import OperationResult
from rclpy.qos import QoSProfile

STOP = {Operate.Request.POWER_OFF, Operate.Request.DISARM, Operate.Request.EMERGENCY_STOP}


class OperationTest:
    """HTTP受付とROS executorを分離。操作は一回のみ、期限超過は不明扱い。"""

    def __init__(self, node, response_max_age_ms=500, *, scope="test"):
        q = Operate.Request
        # Webからは起動時に許可された型付き操作だけを受け付ける。
        # 最終判定はC++側のOperationGateと基板が行う。
        scopes = {"test": set(range(q.POWER_ON, q.EMERGENCY_STOP+1)),
                  "robot": set(range(q.POWER_ON, q.EMERGENCY_STOP+1)),
                  "power": STOP | {q.POWER_ON}, "stop": STOP,
                  "bench_estop": {q.EMERGENCY_STOP}}
        if scope not in scopes:
            raise ValueError("invalid operation scope")
        self._scope = scope
        self._allowed = frozenset(scopes[scope])
        if type(response_max_age_ms) is not int or not 1 <= response_max_age_ms <= 60000:
            raise ValueError("response_max_age_ms must be 1..60000")
        # CAN応答期限とWebの終端待ちを同じ設定にする。ROS配送の余裕は別。
        self._terminal_wait = response_max_age_ms / 1000 + .25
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

    @property
    def scope(self):
        """起動時に固定した操作範囲。ROS状態の取得とは分離する。"""
        return self._scope

    def snapshot(self):
        with self._lock:
            return {"enabled": True, "scope": self._scope, "allowed_operations": sorted(self._allowed),
                    "ready": self._ready and time.monotonic()-self._ready_at < .25,
                    "operations": [dict(row) for row in self._rows.values()]}

    def submit(self, operation, source):
        q = Operate.Request
        if (type(operation) is not int or type(source) is not int or
                operation not in self._allowed or
                source not in (0, 1) or (operation != q.SELECT_SOURCE and source != 0)):
            raise ValueError("invalid operation or source")
        with self._lock:
            if not self._ready or time.monotonic()-self._ready_at >= .25:
                raise ValueError("operation service unavailable")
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
            # 同一の未送信停止は一つで十分。ESTOP用に最低1枠を残す。
            if operation in STOP:
                for key in self._queue:
                    if self._rows[key]["operation"] == operation:
                        self._rows[key]["at"] = time.monotonic()
                        return key
            capacity = 8 if operation == q.EMERGENCY_STOP else 7
            if len(self._futures) + len(self._queue) >= capacity:
                raise ValueError("too many unresolved service calls")
            # 履歴領域もESTOPのために1枠予約する。
            while len(self._rows) >= (32 if operation == q.EMERGENCY_STOP else 31):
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
                               "correlation_id":uuid.uuid4().hex}
            # 未送信のESTOPを通常停止より先に引き渡す。
            if operation == q.EMERGENCY_STOP:
                self._queue.appendleft(key)
            else:
                self._queue.append(key)
            return key

    def _apply(self, row, event):
        if (row["phase"] != "submitted" or time.monotonic()-row["at"] >= self._terminal_wait or
                row["request_id"] != event[1] or row["operation"] != event[0]):
            return False
        if event[4] != row["correlation_id"]:
            return False
        row["phase"] = "completed"
        row["completion"] = event[2]
        row["wire_result"] = event[3] if event[2] == OperationResult.MATCHED else None
        row["detail"] = "terminal notification; not actual robot state"
        return True

    def _result(self, m):
        # ROS識別子で呼出を区別。壁時計補正はローカル期限を変えない。
        if not m.correlation_id:
            return
        if m.completion not in (1,2,3,4) or (m.completion == 1 and m.wire_result not in range(6)):
            return
        event = (m.operation,m.request_id,m.completion,m.wire_result,m.correlation_id)
        with self._lock:
            matches = [r for r in self._rows.values() if r["phase"] == "submitted"
                       and r["operation"] == event[0] and r["request_id"] == event[1]
                       and r["correlation_id"] == event[4]]
            if len(matches) == 1:
                self._apply(matches[0], event)
            elif any(r["phase"] == "calling" and r["operation"] == event[0]
                     and r["correlation_id"] == event[4] for r in self._rows.values()):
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
                        row["request_id"] = res.request_id
                        row.update(phase="submitted",at=now)
                        for event in list(self._early):
                            if self._apply(row,event):
                                self._early.remove(event)
                                break
                    else:
                        row.update(phase="unknown",detail="invalid response")
                except Exception:
                    row.update(phase="unknown",detail="service error; no retry")
            for row in self._rows.values():
                if row["phase"] == "submitted" and now-row["at"] >= self._terminal_wait:
                    row.update(phase="unknown",detail="terminal result not received; no retry")
            while self._queue:
                key = self._queue.popleft()
                row = self._rows[key]
                if row["operation"] not in STOP and (now - row["at"] >= .25 or not self._ready):
                    row.update(phase="cancelled_local",detail="expired before service dispatch")
                    continue
                try:
                    row.update(phase="calling",at=now)
                    self._futures[key] = self._client.call_async(Operate.Request(
                        operation=row["operation"], source=row["source"],
                        correlation_id=row["correlation_id"]))
                except Exception:
                    row.update(phase="unknown",detail="dispatch error; no retry")
