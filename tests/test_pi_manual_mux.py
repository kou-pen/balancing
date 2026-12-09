#!/usr/bin/env python3
"""実twist_muxを手動専用経路で独立Zenoh上に検証。CANノードは起動しない。"""
import os
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from test_pi_ros_receive import peer_config, stop


def run(directory):
    peer_config(178)
    processes, logs = [], []
    node = None

    try:
        log = (directory / "launch.log").open("w+")
        logs.append(log)
        processes.append(subprocess.Popen(
            ["ros2", "launch", "balancing_bringup", "manual_command.launch.py"],
            stdout=log, stderr=subprocess.STDOUT))
        rclpy.init()
        node = rclpy.create_node("test_client")
        manual = node.create_publisher(TwistStamped, "cmd_vel_manual", 1)
        auto = node.create_publisher(TwistStamped, "cmd_vel_auto", 1)
        output = []
        sub = node.create_subscription(TwistStamped, "cmd_vel", output.append, 10)

        def pump():
            assert all(p.poll() is None for p in processes), "child process exited"
            rclpy.spin_once(node, timeout_sec=0.01)

        def until(condition, label, seconds=5):
            end = time.monotonic() + seconds
            while not condition():
                assert time.monotonic() < end, f"{label}: output={len(output)}"
                pump()

        def drain(seconds=0.15):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pump()

        def message(stamp=None, x=0.25, z=-0.5, frame="base_link"):
            value = TwistStamped()
            stamp = time.time_ns() if stamp is None else stamp
            value.header.stamp.sec, value.header.stamp.nanosec = divmod(stamp, 10**9)
            value.header.frame_id = frame
            value.twist.linear.x = x
            value.twist.angular.z = z
            return value

        def send_and_check(value):
            before = len(output)
            manual.publish(value)
            until(lambda: len(output) > before, "mux forwarding")
            assert output[-1] == value, "stamp and content must remain unchanged"

        until(lambda: manual.get_subscription_count() > 0 and
              node.count_publishers("cmd_vel") > 0, "discovery", 12)
        assert not node.count_publishers("cmd_vel_mux")
        # graph発見はpeer間のデータ経路の確立を保証しない。
        drain(1.0)
        assert auto.get_subscription_count() == 0, "autonomous input must not be registered"
        assert not output
        send_and_check(message())
        print("PASS actual twist_mux stamped manual forwarding / original stamp", flush=True)
        send_and_check(message(x=0.0, z=0.0))
        before = len(output)
        # 手動途絶後も自律へ切り替えない。タイマーから旧値やゼロを自動送信しない。
        for _ in range(10):
            auto.publish(message(x=0.9))
            drain(0.05)
        assert len(output) == before
        send_and_check(message(x=0.5, z=0.0))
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
