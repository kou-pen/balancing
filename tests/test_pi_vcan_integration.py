#!/usr/bin/env python3
"""隔離vcan上で既存ros2_socketcanとPiノードを結合する。実CANは禁止。"""
import json
import os
import socket
import struct
import subprocess
import tempfile
import time
from pathlib import Path

INTERFACE = "vcanbaltest"


def validate_links(links):
    """専用vcanとloopbackだけの名前空間を要求。名前だけでは種類を信用しない。"""
    if len(links) != 2 or {link.get("ifname") for link in links} != {"lo", INTERFACE}:
        raise RuntimeError("isolated namespace with only lo and vcanbaltest required")
    vcan = next(link for link in links if link["ifname"] == INTERFACE)
    if vcan.get("linkinfo", {}).get("info_kind") != "vcan":
        raise RuntimeError("interface must be kernel vcan")
    if any("UP" not in link.get("flags", []) for link in links):
        raise RuntimeError("both isolated interfaces must be UP")


def preflight():
    # ROSやSocketCANを起動する前に検査する。実行インターフェースは引数で変更できない。
    validate_links(json.loads(subprocess.check_output(
        ["ip", "-j", "-details", "link", "show"], text=True)))
    if os.geteuid() == 0:
        raise RuntimeError("test must run unprivileged inside isolated namespace")


def run(directory):
    preflight()
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from balancing_interfaces.msg import PowerStatus, RobotStatus, AttitudeAngle, OperationResult
    from balancing_interfaces.srv import Operate
    from can_msgs.msg import Frame
    from lifecycle_msgs.srv import ChangeState
    from lifecycle_msgs.msg import Transition
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from test_pi_ros_receive import loopback_configs, stop

    port = loopback_configs(directory)
    processes, logs = [], []
    node = bus = None

    def start(package, exe, args):
        log = (directory / (exe + ".log")).open("w+")
        logs.append(log)
        process = subprocess.Popen(
            [str(Path(get_package_prefix(package)) / "lib" / package / exe), *args],
            stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)
        return process

    try:
        router = start("rmw_zenoh_cpp", "rmw_zenohd", [])
        deadline = time.monotonic() + 8
        while True:
            assert router.poll() is None and time.monotonic() < deadline, "router start"
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.05)
        ns = f"/balancing_vcan_{os.getpid()}"
        common = ["--ros-args", "-r", f"__ns:={ns}"]
        start("balancing_can", "balancing_can_receive", common + [
            "-p", "enable_operation_test:=true", "-p", "status_max_age_ms:=1200",
            "-p", "response_max_age_ms:=1000"])
        # 候補を本物のSocketCAN senderにつなぐのはこの隔離テストだけ。
        # loopback=trueにより別RAW socketで送信を観測する。
        for direction in ("receiver", "sender"):
            args = common + ["-r", f"__node:=bus_{direction}",
                             "-p", f"interface:={INTERFACE}", "-p", "enable_can_fd:=false"]
            if direction == "receiver":
                args += ["-p", "use_bus_time:=true", "-p", "warn_on_receive_timeout:=false"]
            else:
                args += ["-p", "enable_frame_loopback:=true",
                         "-r", "to_can_bus:=operation_frame_candidate"]
            start("ros2_socketcan", f"socket_can_{direction}_node_exe", args)

        rclpy.init()
        node = rclpy.create_node("test_client", namespace=ns)
        bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        bus.bind((INTERFACE,))
        bus.setblocking(False)
        latest, results, raw_frames, bus_frames = {}, [], [], []
        subscriptions = [
            node.create_subscription(PowerStatus, "power/status", lambda m: latest.update(power=m), 10),
            node.create_subscription(RobotStatus, "robot/status", lambda m: latest.update(robot=m), 10),
            node.create_subscription(AttitudeAngle, "robot/attitude", lambda m: latest.update(angle=m),
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)),
            node.create_subscription(OperationResult, "robot/operation_result", results.append, 16),
            node.create_subscription(Frame, "from_can_bus", raw_frames.append, 64),
        ]
        client = node.create_client(Operate, "robot/operate")

        def pump():
            assert all(p.poll() is None for p in processes), "child process exited"
            rclpy.spin_once(node, timeout_sec=0.01)
            while True:
                try:
                    packet = bus.recv(16)
                except BlockingIOError:
                    break
                ident, length, data = struct.unpack("=IB3x8s", packet)
                bus_frames.append((ident, data[:length]))

        def until(condition, label, seconds=6):
            end = time.monotonic() + seconds
            while not condition():
                if time.monotonic() >= end:
                    raise AssertionError(f"{label}: latest={latest}, bus={bus_frames}, results={results}")
                pump()

        def drain(seconds=0.15):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pump()

        # Lifecycleは実際のサービスでconfigure/activate。起動しただけでは送受信しない。
        for direction in ("receiver", "sender"):
            lifecycle = node.create_client(ChangeState, f"bus_{direction}/change_state")
            until(lifecycle.service_is_ready, "lifecycle discovery", 12)
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = transition
                future = lifecycle.call_async(req)
                until(future.done, "lifecycle transition")
                assert future.result().success, (direction, transition)
            node.destroy_client(lifecycle)

        until(lambda: client.service_is_ready() and node.count_publishers("from_can_bus") > 0
              and node.count_subscribers("operation_frame_candidate") > 0
              and all(k in latest for k in ("power", "robot")), "ROS discovery", 12)
        drain()

        def send(ident, data, extended=True):
            # Linux struct can_frame: native can_id, DLC, padding, 8 bytes.
            can_id = ident | (socket.CAN_EFF_FLAG if extended else 0)
            assert bus.send(struct.pack("=IB3x8s", can_id, len(data), data.ljust(8, b"\0"))) == 16

        def report(power, robot, source=1, seq=42):
            start_ns = time.time_ns()
            send(0x0840BC03, struct.pack(">BBHHH", power, 0, 0, seq, 0))
            send(0x0CC04C01, struct.pack(">BBHHH", robot, source, 0, 0, 0))
            until(lambda: latest["power"].fresh and latest["robot"].fresh
                  and latest["power"].sequence == seq and latest["power"].state == power
                  and latest["robot"].state == robot and latest["robot"].source == source, "status")
            until(lambda: any(f.id == 0x0840BC03 and f.data[5] == seq for f in raw_frames),
                  "raw status")
            f = next(f for f in reversed(raw_frames) if f.id == 0x0840BC03 and f.data[5] == seq)
            stamp_ns = f.header.stamp.sec * 10**9 + f.header.stamp.nanosec
            assert start_ns // 1000 * 1000 <= stamp_ns <= time.time_ns(), "kernel timestamp"

        def call(op, source=0):
            future = client.call_async(Operate.Request(operation=op, source=source))
            until(future.done, "operate")
            return future.result()

        def operation(op, ident, source=0, tracked=True):
            before = len(bus_frames)
            res = call(op, source)
            expected = Operate.Response.SUBMITTED if tracked else Operate.Response.SUBMITTED_UNTRACKED
            assert res.submission == expected, res
            payload = struct.pack(">H", res.request_id) if tracked else b""
            if op == Operate.Request.SELECT_SOURCE:
                payload += bytes([source])
            until(lambda: len(bus_frames) > before, "actual vcan transmission")
            assert bus_frames[before:] == [(ident | socket.CAN_EFF_FLAG, payload)], bus_frames
            return res.request_id

        def result(op, reqid, completion, wire=None):
            until(lambda: any(r.operation == op and r.request_id == reqid for r in results), "result")
            matches = [r for r in results if r.operation == op and r.request_id == reqid]
            assert len(matches) == 1 and matches[0].completion == completion, matches
            if wire is not None:
                assert matches[0].wire_result == wire

        q = Operate.Request
        assert not latest["power"].has_sample and not latest["robot"].has_sample
        assert call(q.ARM).submission == Operate.Response.REJECTED
        drain()
        assert not bus_frames
        report(0, 0, 1, 42)
        send(0x0CC04C02, struct.pack(">ff", 0.25, -0.5))
        until(lambda: "angle" in latest, "attitude")
        assert (latest["angle"].pitch_rad, latest["angle"].roll_rad) == (0.25, -0.5)
        print("PASS vcan -> kernel timestamp -> ros2_socketcan -> status and attitude", flush=True)

        rid = operation(q.POWER_ON, 0x0840C801)
        # 番号不一致の応答を送った後、正しい応答でのみ完了させる。
        send(0x08408C04, struct.pack(">HHBBBB", rid + 1, 1, 0, 2, 0, 0))
        drain()
        assert not results
        send(0x08408C04, struct.pack(">HHBBBB", rid, 1, 0, 2, 0, 0))
        result(q.POWER_ON, rid, OperationResult.MATCHED, OperationResult.ACCEPTED)
        until(lambda: not latest["power"].fresh, "matched invalidation")
        assert latest["power"].state == 0
        assert call(q.ARM).submission == Operate.Response.REJECTED
        report(2, 0, 1, 43)
        print("PASS service -> sender -> vcan -> matching response; accepted != ON", flush=True)

        arm = operation(q.ARM, 0x0880C402)
        stop_id = operation(q.DISARM, 0x0480C403)
        result(q.ARM, arm, OperationResult.CANCELLED)
        send(0x08804C06, struct.pack(">HHBBBB", arm, 2, 0, 1, 0, 0))
        send(0x08804C06, struct.pack(">HHBBBB", stop_id, 3, 0, 0, 0, 0))
        result(q.DISARM, stop_id, OperationResult.MATCHED)
        operation(q.EMERGENCY_STOP, 0x0004FC01, tracked=False)
        drain()
        assert len([r for r in results if r.request_id == arm]) == 1
        print("PASS stop cancellation / late response rejection / DLC0 ESTOP on vcan", flush=True)

        report(2, 0, 1, 44)
        pending = operation(q.ARM, 0x0880C402)
        before = len(bus_frames)
        result(q.ARM, pending, OperationResult.TIMEOUT)
        until(lambda: not latest["power"].fresh and not latest["robot"].fresh, "expired status")
        drain()
        assert len(bus_frames) == before
        print("PASS no response / stale status / no automatic CAN retransmission", flush=True)
    finally:
        if bus is not None:
            bus.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.seek(0)
            print(log.read()[-2500:])
            log.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-test-") as directory:
        run(Path(directory))
    print("VCAN integration PASS")
