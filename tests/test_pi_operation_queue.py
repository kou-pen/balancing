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
    "balancing_interfaces.srv": types.SimpleNamespace(Operate=types.SimpleNamespace(Request=Request)),
    "balancing_interfaces.msg": types.SimpleNamespace(OperationResult=object),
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

    def test_stop_during_unresolved_arm(self):
        self.ops.submit(Request.ARM, 0)
        self.ops._tick()
        self.ops.submit(Request.EMERGENCY_STOP, 0)
        with self.assertRaises(ValueError):
            self.ops.submit(Request.POWER_ON, 0)
        self.ops._tick()
        self.assertEqual(self.node.sent, [Request.ARM, Request.EMERGENCY_STOP])


if __name__ == "__main__":
    unittest.main(verbosity=2)
