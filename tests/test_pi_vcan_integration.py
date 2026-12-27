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


def run(directory, physical=False):
    preflight()
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from balancing_interfaces.msg import PowerStatus, RobotStatus, AttitudeAngle, OperationResult
    from balancing_interfaces.srv import Operate
    from can_msgs.msg import Frame
    from geometry_msgs.msg import TwistStamped
    from lifecycle_msgs.srv import ChangeState
    from lifecycle_msgs.msg import Transition
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from test_pi_ros_receive import peer_config, stop

    peer_config()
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
        ns = f"/balancing_vcan_{os.getpid()}"
        common = ["--ros-args", "-r", f"__ns:={ns}"]
        # 同じ人工対向局で隔離候補経路と型付き実送信経路を別々に試験。
        # physical=Trueでもpreflight済みのvcanだけを使用し、物理CANは開かない。
        mode_args = ([
            "-p", f"operation_can_interface:={INTERFACE}", "-p", "physical_motion_verified:=true",
            "-p", "physical_motion_max_speed_mps:=1.0", "-p", "physical_motion_max_yaw_rad_s:=2.0",
            "-p", "physical_motion_max_age_ms:=100"] if physical else [
            "-p", "enable_operation_test:=true", "-p", "enable_motion_test:=true",
            "-p", "motion_test_max_speed_mps:=1.0", "-p", "motion_test_max_yaw_rad_s:=2.0"])
        start("balancing_can", "balancing_can_receive", common + mode_args + [
            "-p", "status_max_age_ms:=1200", "-p", "response_max_age_ms:=1000"])
        # 候補を本物のSocketCAN senderにつなぐのはこの隔離テストだけ。
        # loopback=trueにより別RAW socketで送信を観測する。
        directions = ("receiver",) if physical else ("receiver", "sender")
        for direction in directions:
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
        motion_frames = []
        velocity = node.create_publisher(TwistStamped, "cmd_vel", 1)
        subscriptions = [
            node.create_subscription(Frame, "motion_frame_candidate", motion_frames.append, 10),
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
        for direction in directions:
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
              and (physical or node.count_subscribers("operation_frame_candidate") > 0)
              and velocity.get_subscription_count() == 1
              and node.count_publishers("motion_frame_candidate") == (0 if physical else 1)
              and all(k in latest for k in ("power", "robot")), "ROS discovery", 12)
        if physical:
            assert node.count_publishers("operation_frame_candidate") == 0
        # graph発見直後の経路確立待ち。既存の鮮度・応答期限は変えない。
        drain(1.0)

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

        if physical:
            report(2, 3, 1, 60)
            rid = operation(q.CLEAR_FAULT, 0x0880C404)
            send(0x08804C06, struct.pack(">HHBBBB", rid, 4, 0, 0, 0, 0))
            result(q.CLEAR_FAULT, rid, OperationResult.MATCHED)
            report(2, 0, 1, 61)
            rid = operation(q.SELECT_SOURCE, 0x0880C405, source=0)
            send(0x08804C06, struct.pack(">HHBBBB", rid, 5, 0, 0, 0, 0))
            result(q.SELECT_SOURCE, rid, OperationResult.MATCHED)
        # 人工試験は速度候補のみ。物理用途の分岐では実SocketCAN送信を隔離vcanで観測。
        def twist(speed=0.0, yaw=0.0, age_ns=0, frame_id="base_link", other=0.0):
            m = TwistStamped()
            sec, ns = divmod(time.time_ns() - age_ns, 10**9)
            m.header.stamp.sec = sec
            m.header.stamp.nanosec = ns
            m.header.frame_id = frame_id
            m.twist.linear.x, m.twist.angular.z = float(speed), float(yaw)
            m.twist.linear.y = float(other)
            return m

        def reject(m):
            observed = bus_frames if physical else motion_frames
            count = len(observed)
            velocity.publish(m)
            drain()
            assert len(observed) == count, "unexpected motion output"

        def accept(m):
            observed = bus_frames if physical else motion_frames
            count = len(observed)
            velocity.publish(m)
            until(lambda: len(observed) > count, "motion output")
            payload = struct.pack(">ff", m.twist.linear.x, m.twist.angular.z)
            if physical:
                assert observed[-1] == (0x0880C401 | socket.CAN_EFF_FLAG, payload)
            else:
                f = motion_frames[-1]
                assert f.id == 0x0880C401 and f.is_extended and f.dlc == 8
                assert not f.is_rtr and not f.is_error
                assert f.header.stamp == m.header.stamp
                assert bytes(f.data) == payload
            drain()
            assert len(observed) == count + 1

        before = len(bus_frames)
        reject(twist())
        report(2, 0, 1, 45)
        reject(twist(0.5, 0))
        accept(twist())  # DISARMEDでの新規中立入力。
        report(2, 2, 1, 46)
        sample = twist(0.5, -1.0)
        accept(sample)
        reject(sample)  # 同じ生成時刻の再送。
        reject(twist(0.5, 0, age_ns=200_000_000))
        report(2, 2, 1, 47)
        accept(twist(0.25, 0.5, frame_id="", other=1e-9))
        reject(twist(0.5, 0, frame_id="map"))
        reject(twist(0.5, 0, other=0.1))
        reject(twist(1.5, 0))
        reject(twist(float("nan"), 0))
        report(2, 0, 0, 48)
        reject(twist())
        report(2, 2, 1, 49)
        accept(twist(-0.5, 1.0))
        until(lambda: not latest["power"].fresh and not latest["robot"].fresh, "motion status expiry")
        reject(twist())
        if physical:
            assert len(bus_frames) == before + 4
            print("PASS typed operation and bounded motion -> direct vcan; no raw candidate sender or retry", flush=True)
        else:
            assert len(bus_frames) == before, "motion test must not transmit on vcan"
            print("PASS ROS cmd_vel -> motion candidate; stale/invalid rejected; no CAN transmission", flush=True)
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


def run_stop_only(directory, power_bench=False):
    """停止専用またはF303単体の送信経路を隔離vcanで検証。物理CANは開かない。"""
    preflight()
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from balancing_interfaces.srv import Operate
    from balancing_interfaces.msg import OperationResult, PowerStatus, RobotStatus
    from can_msgs.msg import Frame
    from lifecycle_msgs.srv import ChangeState
    from lifecycle_msgs.msg import Transition
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from test_pi_ros_receive import peer_config, stop
    peer_config()
    # 同一プロセスで停止専用と単体電源試験を順に実行しても旧graphを混ぜない。
    mode = "power_bench" if power_bench else "stop_only"
    ns = f"/balancing_{mode}_{os.getpid()}"
    executable = Path(get_package_prefix("balancing_can")) / "lib/balancing_can/balancing_can_receive"
    node = bus = proc = receiver = None
    with (directory / "stop-only.log").open("w+") as log, \
            (directory / "receiver.log").open("w+") as rx_log:
        try:
            proc = subprocess.Popen([str(executable), "--ros-args", "-r", f"__ns:={ns}",
                                     *(["-p", f"operation_can_interface:={INTERFACE}",
                                        "-p", "power_bench_only:=true"] if power_bench else
                                       ["-p", f"stop_can_interface:={INTERFACE}"])],
                                    stdout=log, stderr=subprocess.STDOUT)
            # 人工応答も実vcanからカーネルstamp付き受信経路へ流す。
            rx_exe = Path(get_package_prefix("ros2_socketcan")) / "lib/ros2_socketcan/socket_can_receiver_node_exe"
            receiver = subprocess.Popen([str(rx_exe), "--ros-args", "-r", f"__ns:={ns}",
                                         "-r", "__node:=bus_receiver", "-p", f"interface:={INTERFACE}",
                                         "-p", "enable_can_fd:=false", "-p", "use_bus_time:=true",
                                         "-p", "warn_on_receive_timeout:=false"],
                                        stdout=rx_log, stderr=subprocess.STDOUT)
            rclpy.init()
            node = rclpy.create_node("test_stop", namespace=ns)
            client = node.create_client(Operate, "robot/operate")
            latest, results, raw = {}, [], []
            observers = [node.create_subscription(PowerStatus, "power/status", lambda m: latest.update(power=m), 10),
                         node.create_subscription(RobotStatus, "robot/status", lambda m: latest.update(robot=m), 10),
                         node.create_subscription(Frame, "from_can_bus", raw.append,
                                                  QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT))]
            sub = node.create_subscription(OperationResult, "robot/operation_result", results.append, 10)
            bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            bus.bind((INTERFACE,))
            bus.setblocking(False)
            frames = []

            def pump():
                assert proc.poll() is None and receiver.poll() is None
                rclpy.spin_once(node, timeout_sec=0.01)
                while True:
                    try:
                        i, n, d = struct.unpack("=IB3x8s", bus.recv(16))
                    except BlockingIOError:
                        break
                    frames.append((i, d[:n]))

            def until(condition, timeout=5):
                end = time.monotonic() + timeout
                while not condition():
                    assert time.monotonic() < end, (frames, results)
                    pump()

            def drain(seconds=0.15):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    pump()

            def call(op, source=0):
                f = client.call_async(Operate.Request(operation=op, source=source))
                until(f.done)
                return f.result()

            def receive(identifier, payload):
                before = len(raw)
                stamp = time.time_ns()
                ident = identifier | socket.CAN_EFF_FLAG
                assert bus.send(struct.pack("=IB3x8s", ident, len(payload), payload.ljust(8, b"\0"))) == 16
                until(lambda: any(f.id == identifier and bytes(f.data[:f.dlc]) == payload for f in raw[before:]))
                received = next(f for f in raw[before:] if f.id == identifier and bytes(f.data[:f.dlc]) == payload)
                assert stamp // 1000 * 1000 <= received.header.stamp.sec * 10**9 + received.header.stamp.nanosec <= time.time_ns()

            lifecycle = node.create_client(ChangeState, "bus_receiver/change_state")
            until(lifecycle.service_is_ready, 12)
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = transition
                future = lifecycle.call_async(req)
                until(future.done)
                assert future.result().success
            node.destroy_client(lifecycle)
            until(lambda: client.service_is_ready() and node.count_publishers("from_can_bus") == 1
                  and sub.get_publisher_count() > 0 and all(k in latest for k in ("power", "robot")), 12)
            drain(1.0)
            assert node.count_publishers("operation_frame_candidate") == 0
            assert node.count_publishers("motion_frame_candidate") == 0
            assert node.count_subscribers("cmd_vel") == 0
            q = Operate.Request
            for op in (q.POWER_ON, q.ARM, q.CLEAR_FAULT, q.SELECT_SOURCE, 255):
                assert call(op).submission == Operate.Response.REJECTED
            assert call(q.POWER_OFF, 1).submission == Operate.Response.REJECTED
            drain()
            assert not frames
            if power_bench:
                # F303の状態だけで明示ONを受理。応答と状態は別。
                receive(0x0840BC03, struct.pack(">BBHHH", 0, 0, 0, 1, 0))
                until(lambda: latest["power"].fresh and latest["power"].sequence == 1)
                res = call(q.POWER_ON)
                assert res.submission == Operate.Response.SUBMITTED
                until(lambda: len(frames) == 1)
                assert frames[0] == (0x0840C801 | socket.CAN_EFF_FLAG, struct.pack(">H", res.request_id))
                assert call(q.POWER_ON).submission == Operate.Response.REJECTED
                receive(0x08408C04, struct.pack(">HHBBBB", res.request_id, 1, 0, 2, 0, 0))
                until(lambda: any(m.request_id == res.request_id and m.completion == OperationResult.MATCHED for m in results))
                # 受理応答だけでONにしない。新規状態報告を待つ。
                until(lambda: not latest["power"].fresh)
                assert latest["power"].state == PowerStatus.OFF
                assert call(q.POWER_ON).submission == Operate.Response.REJECTED
                # F446報告が一度でもあれば単体構成とみなさない。鮮度失効後も拒否。
                receive(0x0CC04C01, struct.pack(">BBHHH", 0, 1, 0, 0, 0))
                until(lambda: latest["robot"].has_sample)
                until(lambda: not latest["robot"].fresh)
                receive(0x0840BC03, struct.pack(">BBHHH", 0, 0, 0, 2, 0))
                until(lambda: latest["power"].fresh and latest["power"].sequence == 2)
                assert call(q.POWER_ON).submission == Operate.Response.REJECTED
                for op in (q.ARM, q.CLEAR_FAULT, q.SELECT_SOURCE):
                    assert call(op).submission == Operate.Response.REJECTED
                drain()
                assert len(frames) == 1
                frames.clear()
            # 状態報告が不明でも停止は許可し、結果と状態成立は区別する。
            for op, ident, response, reg in ((q.POWER_OFF, 0x0440C802, 0x08408C04, 2),
                                              (q.DISARM, 0x0480C403, 0x08804C06, 3)):
                before = len(frames)
                res = call(op)
                assert res.submission == Operate.Response.SUBMITTED
                until(lambda: len(frames) > before)
                assert frames[before:] == [(ident | socket.CAN_EFF_FLAG, struct.pack(">H", res.request_id))]
                receive(response, struct.pack(">HHBBBB", res.request_id, reg, 0, 3, 0, 0))
                until(lambda: any(m.request_id == res.request_id and m.operation == op
                                  and m.completion == OperationResult.MATCHED for m in results))
                drain()
                assert len(frames) == before + 1
            res = call(q.EMERGENCY_STOP)
            assert res.submission == Operate.Response.SUBMITTED_UNTRACKED
            expected_count = 3
            until(lambda: len(frames) == expected_count)
            assert frames[-1] == (0x0004FC01 | socket.CAN_EFF_FLAG, b"")
            drain()
            assert len(frames) == expected_count
            print("PASS F303-only operation / robot observation blocks ON / exact stops" if power_bench else
                  "PASS stop-only service -> direct SocketCAN / exact replies / no drive frames", flush=True)
        finally:
            if bus is not None:
                bus.close()
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            stop(receiver)
            stop(proc)
            for output in (log, rx_log):
                output.seek(0)
                print(output.read()[-2000:])


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-test-") as directory:
        run(Path(directory))
    # 同じ隔離名前空間の中で、今度は製品の受信専用Launchを使う。
    # import前に再度検査し、別のネットワークでは実行しない。
    preflight()
    from test_pi_monitor_launch import run as run_monitor
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-monitor-") as directory:
        run_monitor(Path(directory), isolated_vcan=True)
    from test_pi_bench_monitor_vcan import run as run_bench_monitor
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-bench-") as directory:
        run_bench_monitor(Path(directory))
    from test_pi_full_operation import run as run_full_operation
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-full-") as directory:
        run_full_operation(Path(directory))
    from pi_three_peer_fixture import build_fixture
    executable = build_fixture()
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-three-peer-") as directory:
        run_full_operation(Path(directory), board_executable=executable)
    # 同じROS/Python環境でHTTPルートの境界も回帰。物理CAN接続なし。
    from test_pi_remote_monitor_api import run as run_remote_api
    from test_pi_web_input_api import run as run_input_api
    run_remote_api()
    run_input_api()
    # CANを開かない単体ROSノード試験で、購読者未発見時の停止候補を確認する。
    from test_pi_ros_operation import run as run_ros_operation
    with tempfile.TemporaryDirectory(prefix="balancing-ros-operation-") as directory:
        run_ros_operation(Path(directory))
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-stop-only-") as directory:
        run_stop_only(Path(directory))
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-physical-operation-") as directory:
        run(Path(directory), physical=True)
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-power-bench-") as directory:
        run_stop_only(Path(directory), power_bench=True)
    from test_pi_physical_web_vcan import run as run_physical_web
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-physical-web-") as directory:
        run_physical_web(Path(directory))
    from test_pi_six_axis_monitor_vcan import run as run_six_axis_monitor
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-six-axis-monitor-") as directory:
        run_six_axis_monitor(Path(directory))
    from test_pi_physical_web_motion_vcan import run as run_physical_web_motion
    with tempfile.TemporaryDirectory(prefix="balancing-vcan-physical-web-motion-") as directory:
        run_physical_web_motion(Path(directory))
    print("VCAN integration PASS")
