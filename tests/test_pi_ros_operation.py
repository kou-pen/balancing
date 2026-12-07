#!/usr/bin/env python3
"""操作受付と応答照合を人工フレームだけで検証。CANポートは開かない。"""
import os
import socket
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from balancing_interfaces.msg import OperationResult, PowerStatus, RobotStatus
from balancing_interfaces.srv import Operate
from can_msgs.msg import Frame
from test_pi_ros_receive import loopback_configs, stop


def run(directory):
    port = loopback_configs(directory)
    router = receiver = node = None
    with (directory / "router.log").open("w+") as router_log, \
            (directory / "receiver.log").open("w+") as receiver_log:
        try:
            router = subprocess.Popen(
                [str(Path(get_package_prefix("rmw_zenoh_cpp")) / "lib/rmw_zenoh_cpp/rmw_zenohd")],
                stdout=router_log, stderr=subprocess.STDOUT)
            deadline = time.monotonic() + 8
            while True:
                assert router.poll() is None and time.monotonic() < deadline, "router start"
                try:
                    with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                        break
                except OSError:
                    time.sleep(0.05)
            namespace = f"/balancing_op_test_{os.getpid()}"
            receiver = subprocess.Popen(
                [str(Path(get_package_prefix("balancing_can")) / "lib/balancing_can/balancing_can_receive"),
                 "--ros-args", "-r", f"__ns:={namespace}", "-p", "enable_operation_test:=true",
                 "-p", "status_max_age_ms:=1000", "-p", "response_max_age_ms:=800"],
                stdout=receiver_log, stderr=subprocess.STDOUT)
            rclpy.init()
            node = rclpy.create_node("test_client", namespace=namespace)
            pub = node.create_publisher(Frame, "from_can_bus", 10)
            client = node.create_client(Operate, "robot/operate")
            latest = {}
            candidates = []
            results = []
            subscriptions = [
                node.create_subscription(PowerStatus, "power/status", lambda m: latest.update(power=m), 10),
                node.create_subscription(RobotStatus, "robot/status", lambda m: latest.update(robot=m), 10),
                node.create_subscription(OperationResult, "robot/operation_result", results.append, 16),
            ]

            def until(condition, label, seconds=5):
                end = time.monotonic() + seconds
                while not condition():
                    if receiver.poll() is not None or time.monotonic() > end:
                        raise AssertionError(f"{label}: state={latest}, candidates={len(candidates)}, results={results}")
                    rclpy.spin_once(node, timeout_sec=0.02)

            def drain(seconds=0.12):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.01)

            def call(op, source=0):
                request = Operate.Request(operation=op, source=source)
                future = client.call_async(request)
                until(future.done, "service response")
                return future.result()

            def send(identifier, data=b"", error=False):
                f = Frame(id=identifier, is_extended=True, is_error=error, dlc=len(data),
                          data=list(data.ljust(8, b"\0")))
                f.header.stamp.sec, f.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
                pub.publish(f)

            def report(p, r, source=1):
                send(0x0840BC03, struct.pack(">BBHHH", p, 0, 0, 1, 0))
                send(0x0CC04C01, struct.pack(">BBHHH", r, source, 0, 0, 0))
                until(lambda: all(k in latest and latest[k].fresh for k in ("power", "robot")) and
                      latest["power"].state == p and latest["robot"].state == r and
                      latest["robot"].source == source, "fresh reports")

            def accepted(op, ident, source=0, tracked=True):
                before = len(candidates)
                res = call(op, source)
                assert res.submission == (Operate.Response.SUBMITTED if tracked else
                                          Operate.Response.SUBMITTED_UNTRACKED), res
                until(lambda: len(candidates) > before, "candidate")
                f = candidates[-1]
                assert len(candidates) == before + 1 and f.id == ident and f.is_extended
                assert not f.is_error and not f.is_rtr
                if tracked:
                    assert f.dlc == (3 if op == Operate.Request.SELECT_SOURCE else 2)
                    assert bytes(f.data[:2]) == struct.pack(">H", res.request_id)
                else:
                    assert f.dlc == 0
                if op == Operate.Request.SELECT_SOURCE:
                    assert f.data[2] == source
                return res.request_id

            def ack(op, request_id, result=0):
                if op in (Operate.Request.POWER_ON, Operate.Request.POWER_OFF):
                    send(0x08408C04, struct.pack(">HHBBBB", request_id, op, result, 2, 0, 0))
                else:
                    # ROS番号とCAN Register番号が異なる。
                    send(0x08804C06, struct.pack(">HHBBBB", request_id, op - 1, result, 1, 0, 0))

            def completed(op, request_id, completion, wire=None):
                until(lambda: any(m.operation == op and m.request_id == request_id for m in results),
                      "terminal result")
                relevant = [m for m in results if m.operation == op and m.request_id == request_id]
                assert len(relevant) == 1 and relevant[0].completion == completion, relevant
                if wire is not None:
                    assert relevant[0].wire_result == wire
                return relevant[0]

            q = Operate.Request
            response = Operate.Response
            until(lambda: client.service_is_ready() and pub.get_subscription_count() > 0 and
                  node.count_publishers("robot/operation_result") > 0 and
                  node.count_publishers("operation_frame_candidate") > 0 and
                  all(k in latest for k in ("power", "robot")), "discovery", 12)
            assert node.count_publishers("to_can_bus") == 0
            assert call(q.ARM).submission == response.REJECTED
            assert call(q.POWER_OFF).submission == response.REJECTED  # 受け手がない。成功と偽らない。
            candidate_sub = node.create_subscription(Frame, "operation_frame_candidate", candidates.append, 10)
            until(lambda: candidate_sub.get_publisher_count() > 0, "consumer discovery")
            drain()
            assert call(255).submission == response.REJECTED
            assert call(q.ARM, 1).submission == response.REJECTED
            assert call(q.SELECT_SOURCE, 2).submission == response.REJECTED
            assert not candidates
            print("PASS unknown/stale/invalid/no-consumer rejection / no physical send topic", flush=True)

            report(0, 0, 0)
            assert call(q.ARM).submission == response.REJECTED
            power_id = accepted(q.POWER_ON, 0x0840C801)
            assert call(q.SELECT_SOURCE, 1).submission == response.REJECTED
            ack(q.POWER_OFF, power_id)  # 同一番号でも種別が違う応答は無視。
            ack(q.POWER_ON, power_id + 1)
            drain()
            assert not results
            ack(q.POWER_ON, power_id)
            completed(q.POWER_ON, power_id, OperationResult.MATCHED, OperationResult.ACCEPTED)
            until(lambda: not latest["power"].fresh and not latest["robot"].fresh, "result invalidates cache")
            assert latest["power"].state == 0
            assert call(q.ARM).submission == response.REJECTED
            ack(q.POWER_ON, power_id)
            drain()
            assert len(results) == 1
            print("PASS exact power response / duplicate rejection / accepted is not ON", flush=True)

            report(2, 0, 0)
            assert call(q.ARM).submission == response.REJECTED
            select_id = accepted(q.SELECT_SOURCE, 0x0880C405, 1)
            ack(q.SELECT_SOURCE, select_id)
            completed(q.SELECT_SOURCE, select_id, OperationResult.MATCHED, OperationResult.ACCEPTED)
            until(lambda: not latest["robot"].fresh, "select result")
            assert latest["robot"].source == 0
            report(2, 0, 1)
            arm_id = accepted(q.ARM, 0x0880C402)
            # 電源停止を別宛先のARM応答待ちにも優先。旧応答は成功扱いしない。
            off_id = accepted(q.POWER_OFF, 0x0440C802)
            completed(q.ARM, arm_id, OperationResult.CANCELLED)
            ack(q.ARM, arm_id)
            ack(q.POWER_OFF, off_id)
            completed(q.POWER_OFF, off_id, OperationResult.MATCHED, OperationResult.ACCEPTED)
            drain()
            assert len([m for m in results if m.request_id == arm_id]) == 1
            print("PASS source selection / ARM preflight / cross-endpoint stop cancellation", flush=True)

            # 鮮度がなくても停止要求を試験候補へ渡す。
            disarm_id = accepted(q.DISARM, 0x0480C403)
            accepted(q.EMERGENCY_STOP, 0x0004FC01, tracked=False)
            completed(q.DISARM, disarm_id, OperationResult.CANCELLED)
            ack(q.DISARM, disarm_id)
            drain()
            assert len([m for m in results if m.request_id == disarm_id]) == 1
            report(2, 3, 1)
            clear_id = accepted(q.CLEAR_FAULT, 0x0880C404)
            completed(q.CLEAR_FAULT, clear_id, OperationResult.TIMEOUT)
            ack(q.CLEAR_FAULT, clear_id)
            drain()
            assert len([m for m in results if m.request_id == clear_id]) == 1
            assert call(q.CLEAR_FAULT).submission == response.REJECTED
            print("PASS stop with unknown state / ESTOP / timeout and no retry", flush=True)

            report(2, 3, 1)
            clear_id2 = accepted(q.CLEAR_FAULT, 0x0880C404)
            send(0x40, error=True)
            completed(q.CLEAR_FAULT, clear_id2, OperationResult.CANCELLED)
            report(2, 0, 1)
            arm_id2 = accepted(q.ARM, 0x0880C402)
            node.destroy_subscription(candidate_sub)
            completed(q.ARM, arm_id2, OperationResult.TRANSPORT_ERROR)
            assert call(q.EMERGENCY_STOP).submission == response.REJECTED
            ids = [power_id, select_id, arm_id, off_id, disarm_id, clear_id, clear_id2, arm_id2]
            assert ids == sorted(set(ids)) and ids[0] > 0
            assert len(candidates) == 9
            assert len(results) == len(ids)
            print("PASS error/consumer loss terminal outcomes / monotonic IDs / all seven operation types", flush=True)
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            stop(receiver)
            stop(router)
            for log in (receiver_log, router_log):
                log.seek(0)
                print(log.read()[-2500:])


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-op-test-") as directory:
        run(Path(directory))
    print("ROS operation candidate integration PASS")
