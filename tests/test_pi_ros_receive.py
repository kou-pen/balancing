#!/usr/bin/env python3
"""独立したloopback Zenoh上でCAN受信ノードのROS境界を検証する。
SocketCANノードを起動せず、can0/vcan0を開かない。入力は人工CANフレームのみ。
"""
import os
import signal
import socket
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from balancing_interfaces import msg
from can_msgs.msg import Frame
from rclpy.qos import QoSProfile, ReliabilityPolicy


def loopback_configs(directory):
    # 既定のZenoh設定のROS固有値を保持し、接続先だけ専用loopbackに置き換える。
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    config = Path(get_package_share_directory("rmw_zenoh_cpp")) / "config"
    for kind, old in (("ROUTER", "tcp/[::]:7447"), ("SESSION", "tcp/localhost:7447")):
        original = (config / f"DEFAULT_RMW_ZENOH_{kind}_CONFIG.json5").read_text()
        # コメントにも例があるため、引用符付きの実値を最後の出現位置で置換する。
        if kind == "ROUTER":
            old = '"tcp/[::]:7447"'
        else:
            old = '"tcp/localhost:7447"'
        head, sep, tail = original.rpartition(old)
        assert sep, f"Unexpected Zenoh {kind} configuration"
        path = directory / f"{kind.lower()}.json5"
        path.write_text(head + f'"tcp/127.0.0.1:{port}"' + tail)
        os.environ[f"ZENOH_{kind}_CONFIG_URI"] = str(path)
    # 外部のoverrideを継承しない。専用domainとnamespaceも使用する。
    os.environ.pop("ZENOH_CONFIG_OVERRIDE", None)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_zenoh_cpp"
    os.environ["ROS_DOMAIN_ID"] = "177"
    return port


def stop(process):
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


def run(directory):
    port = loopback_configs(directory)
    router = None
    receiver = None
    node = None
    with (directory / "router.log").open("w+") as router_log, \
            (directory / "receiver.log").open("w+") as receiver_log:
        try:
            router = subprocess.Popen(
                [str(Path(get_package_prefix("rmw_zenoh_cpp")) / "lib/rmw_zenoh_cpp/rmw_zenohd")],
                stdout=router_log, stderr=subprocess.STDOUT)
            end = time.monotonic() + 8
            while True:
                if router.poll() is not None or time.monotonic() > end:
                    raise RuntimeError("Isolated router failed to start")
                try:
                    with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                        break
                except OSError:
                    time.sleep(0.05)
            ns = f"/balancing_rx_test_{os.getpid()}"
            receiver = subprocess.Popen(
                [str(Path(get_package_prefix("balancing_can")) / "lib/balancing_can/balancing_can_receive"),
                 "--ros-args", "-r", f"__ns:={ns}", "-p", "status_max_age_ms:=600",
                 "-p", "observation_max_age_ms:=300"],
                stdout=receiver_log, stderr=subprocess.STDOUT)
            rclpy.init()
            node = rclpy.create_node("test_client", namespace=ns)
            pub = node.create_publisher(Frame, "from_can_bus", 10)
            latest = {}
            counts = {}
            subscriptions = []

            def capture(topic, value):
                latest[topic] = value
                counts[topic] = counts.get(topic, 0) + 1

            status_topics = {"power/status": msg.PowerStatus, "robot/status": msg.RobotStatus}
            physical = [
                ("robot/attitude", msg.AttitudeAngle, 0x0CC04C02, ("pitch_rad", "roll_rad")),
                ("robot/attitude_rate", msg.AttitudeRate, 0x0CC04C03, ("pitch_rad_s", "roll_rad_s")),
                ("robot/yaw_rate", msg.YawRate, 0x0CC04C04, ("yaw_rad_s",)),
                ("robot/chassis", msg.ChassisState, 0x0CC04C05, ("position_m", "velocity_mps")),
                ("robot/wheel_state", msg.WheelState, 0x0CC04C06, ("left_rad_s", "right_rad_s")),
                ("robot/leg_left", msg.LegState, 0x0CC04C07, ("length_m", "angle_rad")),
                ("robot/leg_right", msg.LegState, 0x0CC04C08, ("length_m", "angle_rad")),
                ("robot/control_target", msg.ControlTarget, 0x0CC04C09, ("velocity_mps", "yaw_rate_rad_s")),
            ]
            for topic, typ in status_topics.items():
                subscriptions.append(node.create_subscription(typ, topic, lambda m, t=topic: capture(t, m), 10))
            for topic, typ, _, _ in physical:
                qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
                subscriptions.append(node.create_subscription(typ, topic, lambda m, t=topic: capture(t, m), qos))

            def until(condition, label, seconds=4):
                end = time.monotonic() + seconds
                while not condition():
                    if receiver.poll() is not None or time.monotonic() >= end:
                        raise AssertionError(f"{label}: latest={latest}")
                    rclpy.spin_once(node, timeout_sec=0.02)

            def drain(seconds=0.12):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.01)

            def send(identifier, data=b"", stamp_ns=None, extended=True, rtr=False, error=False, dlc=None):
                f = Frame()
                f.id = identifier
                f.is_extended = extended
                f.is_rtr = rtr
                f.is_error = error
                f.dlc = len(data) if dlc is None else dlc
                f.data = list(data.ljust(8, b"\0"))
                stamp_ns = time.time_ns() if stamp_ns is None else stamp_ns
                f.header.stamp.sec, f.header.stamp.nanosec = divmod(stamp_ns, 10**9)
                pub.publish(f)
                return stamp_ns

            def send_power(seq=42, state=2, stamp_ns=None):
                return send(0x0840BC03, struct.pack(">BBHHH", state, 0xA5, 0x1234, seq, 0), stamp_ns)

            def send_robot(state=2):
                send(0x0CC04C01, struct.pack(">BBHHH", state, 1, 0x1234, 0x0020, 0x4567))

            def fresh_both():
                return all(t in latest and latest[t].fresh for t in status_topics)

            until(lambda: pub.get_subscription_count() > 0 and all(
                node.count_publishers(t) > 0 for t in [*status_topics, *(p[0] for p in physical)]),
                "ROS discovery", 12)
            until(lambda: all(t in latest for t in status_topics), "initial state")
            assert all(not latest[t].has_sample and not latest[t].fresh and
                       not latest[t].request_pending for t in status_topics)
            assert node.count_publishers("to_can_bus") == 0
            assert node.count_publishers("operation_frame_candidate") == 0
            assert node.count_publishers("robot/operation_result") == 0
            assert not any(name.endswith("/robot/operate") for name, _ in node.get_service_names_and_types())
            print("PASS initial unknown state / no send or operation endpoint", flush=True)

            # 片方の報告だけで他方を有効化しない。
            p_stamp = send_power()
            until(lambda: latest["power/status"].fresh, "power")
            assert not latest["robot/status"].has_sample
            p = latest["power/status"]
            assert (p.state, p.flags, p.fault_bits, p.sequence) == (2, 0xA5, 0x1234, 42)
            send_robot()
            until(fresh_both, "robot")
            r = latest["robot/status"]
            assert (r.state, r.source, r.flags, r.fault_bits, r.validity) == (2, 1, 0x1234, 0x20, 0x4567)
            # 古い報告と未照合結果を状態に混入させない。
            send_power(99, 0, p_stamp)
            send_power(99, 0, time.time_ns() - 2_000_000_000)
            send_power(99, 0, time.time_ns() + 2_000_000_000)
            send(0x08408C04, struct.pack(">HHBBBB", 7, 2, 0, 0, 0, 0))
            drain()
            assert latest["power/status"].sequence == 42 and latest["power/status"].state == 2
            print("PASS independent state / exact fields / old-future-duplicate-result rejection", flush=True)

            # 全物理量の型変換・左右独立。人工float32値は正確に表現可能な値。
            for i, (topic, _, ident, fields) in enumerate(physical):
                values = tuple(i + 0.25 if j == 0 else -i - 0.5 for j in range(len(fields)))
                raw = struct.pack(">" + "f" * len(fields), *values)
                stamp = send(ident, raw)
                until(lambda: topic in latest, topic)
                assert tuple(getattr(latest[topic], f) for f in fields) == values, topic
                assert latest[topic].sample_age_us < 300000
                if i == 0:
                    before = counts[topic]
                    send(ident, raw, stamp)
                    send(ident, raw, stamp - 1)
                    send(ident, raw, time.time_ns() - 2_000_000_000)
                    send(ident, raw, time.time_ns() + 2_000_000_000)
                    send(ident, raw, extended=False)
                    send(ident, raw, rtr=True)
                    send(ident, raw, dlc=9)
                    send(ident, struct.pack(">ff", float("nan"), 0.0))
                    drain()
                    assert counts[topic] == before, "invalid observation was emitted"
            print("PASS all 8 observation topics / malformed and stale observation rejection", flush=True)

            # 停止通知と通信エラーで両状態を失効し、境界以前のキューで復帰しない。
            send_power(43)
            send_robot()
            until(lambda: fresh_both() and latest["power/status"].sequence == 43, "refresh")
            old = time.time_ns()
            send(0x00047C01)
            until(lambda: all(not latest[t].fresh for t in status_topics), "ESTOP invalidation")
            send_power(44, stamp_ns=old)
            drain()
            assert not latest["power/status"].fresh and latest["power/status"].sequence == 43
            send_power(45)
            send_robot()
            until(lambda: fresh_both() and latest["power/status"].sequence == 45, "new reports")
            send(0x40, error=True)
            until(lambda: all(not latest[t].fresh for t in status_topics), "error invalidation")
            send_power(46)
            send_robot()
            until(lambda: fresh_both() and latest["power/status"].sequence == 46, "recover")
            until(lambda: all(not latest[t].fresh for t in status_topics), "timeout", 3)
            assert latest["power/status"].has_sample and latest["power/status"].state == 2
            assert latest["power/status"].sample_age_us >= 600000
            print("PASS ESTOP / error / queued-old rejection / recovery / expiry", flush=True)

            # ノード起動後に取得されたが滞留していた時刻で送信する。
            # callback受信時刻で鮮度を更新する実装なら、この独立期限テストが失敗する。
            delayed_stamp = time.time_ns()
            drain(0.40)
            send_power(47, stamp_ns=delayed_stamp)
            send_robot()
            until(lambda: fresh_both() and latest["power/status"].sequence == 47, "delayed sample")
            assert latest["power/status"].sample_age_us >= 350000
            until(lambda: not latest["power/status"].fresh and latest["robot/status"].fresh,
                  "independent expiry", 2)
            assert latest["power/status"].sample_age_us >= 600000
            print("PASS source timestamp age / independent freshness deadline", flush=True)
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
    with tempfile.TemporaryDirectory(prefix="balancing-rx-test-") as directory:
        run(Path(directory))
    print("ROS receive integration PASS")
