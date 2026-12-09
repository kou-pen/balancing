#!/usr/bin/env python3
"""PI-4: ROS接続なしでHTTP受付順と送出順を再現する。"""
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))

# ROS型とクライアント境界だけを模擬する。製品OperationTestをそのまま実行する。
class Request:
    POWER_ON, POWER_OFF, ARM, DISARM, CLEAR_FAULT, SELECT_SOURCE, EMERGENCY_STOP = range(1, 8)

    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


with patch.dict(sys.modules, {
    "balancing_interfaces.srv": types.SimpleNamespace(Operate=types.SimpleNamespace(Request=Request,Response=types.SimpleNamespace(REJECTED=0,SUBMITTED=1,SUBMITTED_UNTRACKED=2))),
    "balancing_interfaces.msg": types.SimpleNamespace(OperationResult=types.SimpleNamespace(MATCHED=1)),
    "rclpy.qos": types.SimpleNamespace(QoSProfile=lambda **kw: kw),
}):
    from balancing_web.operation_test import OperationTest


class Node:
    def __init__(self):
        self.sent = []

    def create_client(self, *args):
        return self

    def create_subscription(self, *args):
        return None

    def create_timer(self, *args):
        return None

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.sent.append(request.operation)
        return types.SimpleNamespace(done=lambda: False)


class StopQueueTest(unittest.TestCase):
    def setUp(self):
        self.node = Node()
        self.ops = OperationTest(self.node)
        self.ops._tick()

    def phase(self, key):
        return next(r["phase"] for r in self.ops.snapshot()["operations"] if r["id"] == key)

    def test_estop_survives_later_stops(self):
        # タイマー前に複数HTTP受付。ESTOPを後続の通常停止で失わない。
        arm = self.ops.submit(Request.ARM, 0)
        estop = self.ops.submit(Request.EMERGENCY_STOP, 0)
        disarm = self.ops.submit(Request.DISARM, 0)
        off = self.ops.submit(Request.POWER_OFF, 0)
        self.assertEqual(self.phase(arm), "cancelled_local")
        for key in (estop, disarm, off):
            self.assertEqual(self.phase(key), "queued")
        self.ops._tick()
        self.assertEqual(self.node.sent, [Request.EMERGENCY_STOP, Request.DISARM, Request.POWER_OFF])
        self.ops._tick()
        self.assertEqual(len(self.node.sent), 3)  # 自動再送なし

    def test_estop_dispatches_before_earlier_stops(self):
        self.ops.submit(Request.POWER_OFF, 0)
        self.ops.submit(Request.DISARM, 0)
        self.ops.submit(Request.EMERGENCY_STOP, 0)
        self.ops._tick()
        self.assertEqual(self.node.sent, [Request.EMERGENCY_STOP, Request.POWER_OFF, Request.DISARM])

    def test_same_wire_id_after_restart_and_early_result(self):
        # ROSの新しい操作識別子で同一CAN番号の過去結果を排除する。
        self.node.call_async=lambda request: types.SimpleNamespace(
            done=lambda:True,result=lambda:types.SimpleNamespace(submission=1,request_id=1,detail="submitted"))
        old=None
        for _ in range(2):
            key=self.ops.submit(Request.POWER_ON,0)
            self.ops._tick()
            row=self.ops._rows[key]
            token=row["correlation_id"]
            if old:
                self.ops._result(types.SimpleNamespace(operation=Request.POWER_ON,request_id=1,
                    completion=1,wire_result=0,correlation_id=old))
                self.assertEqual(self.phase(key),"calling")
            # 壁時計が飛んでも識別子と単調期限で早着結果を照合。
            with patch("time.time_ns",return_value=1):
                self.ops._result(types.SimpleNamespace(operation=Request.POWER_ON,request_id=1,
                    completion=1,wire_result=0,correlation_id=token))
                self.ops._tick()
            self.assertEqual(self.phase(key),"completed")
            old=token
        self.assertFalse(hasattr(self.ops,"_seen"))

    def test_estop_reserved_capacity_and_duplicate_queue(self):
        for _ in range(7):
            self.ops.submit(Request.POWER_OFF, 0)
            self.ops._tick()
        with self.assertRaises(ValueError):
            self.ops.submit(Request.DISARM, 0)
        key = self.ops.submit(Request.EMERGENCY_STOP, 0)
        self.assertEqual(self.ops.submit(Request.EMERGENCY_STOP, 0), key)
        self.ops._tick()
        self.assertEqual(self.node.sent, [Request.POWER_OFF]*7 + [Request.EMERGENCY_STOP])

    def test_configured_terminal_deadline(self):
        self.ops = OperationTest(self.node, response_max_age_ms=3000)
        self.node.call_async=lambda request: types.SimpleNamespace(
            done=lambda:True,result=lambda:types.SimpleNamespace(submission=1,request_id=1,detail="submitted"))
        with patch("time.monotonic", return_value=100):
            self.ops._tick()
            key = self.ops.submit(Request.POWER_ON,0)
            self.ops._tick()
            self.ops._tick()
        with patch("time.monotonic", return_value=102.1):
            self.ops._tick()
            self.assertEqual(self.phase(key), "submitted")
        with patch("time.monotonic", return_value=103.25):
            self.ops._tick()
            self.assertEqual(self.phase(key), "unknown")

    def test_stop_during_unresolved_arm(self):
        self.ops.submit(Request.ARM, 0)
        self.ops._tick()
        self.ops.submit(Request.EMERGENCY_STOP, 0)
        with self.assertRaises(ValueError):
            self.ops.submit(Request.POWER_ON, 0)
        self.ops._tick()
        self.assertEqual(self.node.sent, [Request.ARM, Request.EMERGENCY_STOP])

    def test_stop_never_expires_and_dedup_refreshes_at(self):
        with patch("time.monotonic", return_value=10.0):
            self.ops._tick()
            arm = self.ops.submit(Request.ARM, 0)
        with patch("time.monotonic", return_value=10.30):
            self.ops._tick()
        self.assertEqual(self.phase(arm), "cancelled_local")
        self.assertEqual(self.node.sent, [])

        with patch("time.monotonic", return_value=20.0):
            self.ops._tick()
            estop = self.ops.submit(Request.EMERGENCY_STOP, 0)
            disarm = self.ops.submit(Request.DISARM, 0)
            off = self.ops.submit(Request.POWER_OFF, 0)
        with patch("time.monotonic", return_value=20.1):
            self.assertEqual(self.ops.submit(Request.EMERGENCY_STOP, 0), estop)
            self.assertEqual(self.ops._rows[estop]["at"], 20.1)
        with patch("time.monotonic", return_value=25.0):
            self.node.service_is_ready = lambda: False
            self.ops._tick()
        self.assertEqual(self.node.sent, [Request.EMERGENCY_STOP, Request.DISARM, Request.POWER_OFF])
        for key in (estop, disarm, off):
            self.assertEqual(self.phase(key), "calling")


if __name__ == "__main__":
    unittest.main(verbosity=2)
