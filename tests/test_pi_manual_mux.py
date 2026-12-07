#!/usr/bin/env python3
"""実twist_muxと時刻検査を独立Zenoh上で検証。CANノードは起動しない。"""
import os
import socket
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TwistStamped
from test_pi_ros_receive import loopback_configs, stop


def run(directory):
    port = loopback_configs(directory)
    processes, logs = [], []
    node = None

    def start(package, executable, args):
        log = (directory / (executable + ".log")).open("w+")
        logs.append(log)
        process = subprocess.Popen(
            [str(Path(get_package_prefix(package)) / "lib" / package / executable), *args],
            stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)
        return process

    try:
        router = start("rmw_zenoh_cpp", "rmw_zenohd", [])
        deadline = time.monotonic() + 8
        while True:
            assert router.poll() is None and time.monotonic() < deadline
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.05)
        ns = f"/balancing_mux_test_{os.getpid()}"
        config = Path(get_package_share_directory("balancing_bringup")) / "config/manual_twist_mux.yaml"
        # 本番候補と同じyamlを使う。テストの名前空間に合わせてノードキーだけ置換。
        test_config = directory / "manual_twist_mux.yaml"
        test_config.write_text(config.read_text().replace("twist_mux:", ns + "/twist_mux:", 1))
        args = ["--ros-args", "-r", f"__ns:={ns}"]
        start("twist_mux", "twist_mux", args + ["--params-file", str(test_config),
                                               "-r", "cmd_vel_out:=cmd_vel_mux"])
        start("balancing_bringup", "manual_command_guard", args)
        rclpy.init()
        node = rclpy.create_node("test_client", namespace=ns)
        manual = node.create_publisher(TwistStamped, "cmd_vel_manual", 1)
        auto = node.create_publisher(TwistStamped, "cmd_vel_auto", 1)
        output, mux_output = [], []
        subscriptions = [
            node.create_subscription(TwistStamped, "cmd_vel", output.append, 10),
            node.create_subscription(TwistStamped, "cmd_vel_mux", mux_output.append, 10),
        ]

        def pump():
            assert all(p.poll() is None for p in processes), "child process exited"
            rclpy.spin_once(node, timeout_sec=0.01)

        def until(condition, label, seconds=5):
            end = time.monotonic() + seconds
            while not condition():
                assert time.monotonic() < end, f"{label}: output={len(output)} mux={len(mux_output)}"
                pump()

        def drain(seconds=0.15):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pump()

        def message(stamp=None, x=0.25, z=-0.5, frame="base_link", other=0.0):
            value = TwistStamped()
            stamp = time.time_ns() if stamp is None else stamp
            value.header.stamp.sec, value.header.stamp.nanosec = divmod(stamp, 10**9)
            value.header.frame_id = frame
            value.twist.linear.x = x
            value.twist.angular.z = z
            value.twist.linear.y = other
            return value

        def send_and_check(value, accepted):
            before = len(output)
            mux_before = len(mux_output)
            manual.publish(value)
            until(lambda: len(mux_output) > mux_before, "mux forwarding")
            if accepted:
                until(lambda: len(output) > before, "guard forwarding")
                assert output[-1] == value, "stamp and content must remain unchanged"
            else:
                drain()
                assert len(output) == before, "invalid input forwarded"

        until(lambda: manual.get_subscription_count() > 0 and
              node.count_subscribers("cmd_vel_mux") >= 2 and
              node.count_publishers("cmd_vel") > 0, "discovery", 12)
        drain()
        assert auto.get_subscription_count() == 0, "autonomous input must not be registered"
        assert not output
        v = message()
        send_and_check(v, True)
        print("PASS actual twist_mux stamped manual forwarding / original stamp", flush=True)
        # 生成時刻が古くてもmuxは受信時刻で処理するため、後段guardで必ず拒否する。
        send_and_check(v, False)
        for invalid in (lambda: message(time.time_ns() - 500_000_000),
                        lambda: message(time.time_ns() + 1_000_000_000),
                        lambda: message(0), lambda: message(x=float("nan")),
                        lambda: message(z=float("inf")), lambda: message(other=0.1),
                        lambda: message(frame="map")):
            # 各ケースを発行直前に作る。NaN等が単に期限切れで拒否される誤判定を避ける。
            send_and_check(invalid(), False)
        print("PASS duplicate/stale/future/zero stamp / NaN/Inf / unsupported axis/frame rejection", flush=True)
        send_and_check(message(x=0.0, z=0.0), True)
        before = len(output)
        # 手動途絶後も自律へ切り替えない。タイマーから旧値やゼロを自動送信しない。
        for _ in range(10):
            auto.publish(message(x=0.9))
            drain(0.05)
        assert len(output) == before
        send_and_check(message(x=0.5, z=0.0), True)
        print("PASS no autonomous fallback / no periodic replay / fresh manual recovery", flush=True)
    finally:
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
    with tempfile.TemporaryDirectory(prefix="balancing-mux-test-") as directory:
        run(Path(directory))
    print("Manual command mux integration PASS")
