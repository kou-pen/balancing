#!/usr/bin/env python3
"""独立Zenoh上でROS購読・HTTP配信を検証。実CANも操作ノードも起動しない。"""
import json
import os
import socket
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from balancing_interfaces import msg
from rclpy.qos import QoSProfile, ReliabilityPolicy
from test_pi_ros_receive import loopback_configs, stop


def run(directory):
    port = loopback_configs(directory)
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        http_port = s.getsockname()[1]
    url = f"http://127.0.0.1:{http_port}"
    processes, logs = [], []
    node = None

    def start(package, executable, args):
        log = (directory / (executable + ".log")).open("w+")
        logs.append(log)
        p = subprocess.Popen([str(Path(get_package_prefix(package)) / "lib" / package / executable),
                              *args], stdout=log, stderr=subprocess.STDOUT)
        processes.append(p)
        return p

    def until(fn, label, timeout=8):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            assert all(p.poll() is None for p in processes), label + ": process exited"
            try:
                if fn():
                    return
            except OSError:
                pass
            time.sleep(.01)
        raise AssertionError(label)

    def state():
        with urllib.request.urlopen(url + "/api/state", timeout=1) as response:
            assert response.headers["Cache-Control"] == "no-store"
            return json.load(response)

    try:
        start("rmw_zenoh_cpp", "rmw_zenohd", [])
        def router_ready():
            with socket.create_connection(("127.0.0.1", port), timeout=.1):
                return True
        until(router_ready, "router")
        ns = f"/balancing_web_test_{os.getpid()}"
        start("balancing_web", "monitor", ["--port", str(http_port), "--ros-args", "-r", f"__ns:={ns}"])
        until(lambda: len(state()) == 10, "http ready")
        assert all(v["quality"] == "unknown" and not v["values"] for v in state().values())
        for path, needle in (("/", "機体モニター"), ("/static/monitor.js", "renderCurrent"),
                             ("/static/monitor.css", ".measurements")):
            with urllib.request.urlopen(url + path, timeout=1) as response:
                assert needle in response.read().decode()
        try:
            urllib.request.urlopen(urllib.request.Request(url + "/api/state", data=b"{}"), timeout=1)
            raise AssertionError("POST accepted")
        except urllib.error.HTTPError as e:
            assert e.code == 405
        print("PASS HTTP page/assets, unknown startup, read-only API", flush=True)
        rclpy.init()
        node = rclpy.create_node("test_web", namespace=ns)
        entries = (
            ("power", "power/status", msg.PowerStatus, {"state": 2, "sequence": 42, "has_sample": True, "fresh": True}),
            ("robot", "robot/status", msg.RobotStatus, {"state": 2, "source": 1, "has_sample": True, "fresh": True}),
            ("attitude", "robot/attitude", msg.AttitudeAngle, {"pitch_rad": .25, "roll_rad": -.5}),
            ("attitude_rate", "robot/attitude_rate", msg.AttitudeRate, {"pitch_rad_s": .5, "roll_rad_s": .25}),
            ("yaw_rate", "robot/yaw_rate", msg.YawRate, {"yaw_rad_s": -.5}),
            ("chassis", "robot/chassis", msg.ChassisState, {"position_m": .25, "velocity_mps": .5}),
            ("wheel_state", "robot/wheel_state", msg.WheelState, {"left_rad_s": .5, "right_rad_s": -.5}),
            ("leg_left", "robot/leg_left", msg.LegState, {"length_m": .25, "angle_rad": -.5}),
            ("leg_right", "robot/leg_right", msg.LegState, {"length_m": .125, "angle_rad": .5}),
            ("control_target", "robot/control_target", msg.ControlTarget, {"velocity_mps": .25, "yaw_rate_rad_s": .5}),
        )
        pubs = {}
        for key, topic, typ, values in entries:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE if key in ("power","robot") else ReliabilityPolicy.BEST_EFFORT)
            pubs[key] = (node.create_publisher(typ, topic, qos), typ, values)
        until(lambda: all(p.get_subscription_count() > 0 for p, _, _ in pubs.values()), "discovery", 12)
        def publish(key, **override):
            pub, typ, values = pubs[key]
            m = typ()
            m.stamp.sec, m.stamp.nanosec = divmod(time.time_ns(), 10**9)
            for k, v in {**values, **override}.items():
                setattr(m, k, v)
            pub.publish(m)
        # 同時に全観測を送る。失敗時に古いデータを成功扱いしない。
        for key in pubs:
            publish(key)
        until(lambda: all(v["quality"] == "fresh" for v in state().values()), "all topics", .24)
        actual = state()
        for key, _, _, expected in entries:
            for k, v in expected.items():
                if k not in ("has_sample","fresh"):
                    assert actual[key]["values"][k] == v, (key,k)
        print("PASS all ten ROS topics and exact HTTP values", flush=True)
        publish("power", fresh=False)
        until(lambda: state()["power"]["quality"] == "stale", "upstream stale")
        assert state()["power"]["values"] == {}
        publish("power")
        until(lambda: state()["power"]["quality"] == "fresh", "fresh recovery")
        until(lambda: all(v["quality"] == "stale" for v in state().values()), "publisher silence")
        assert all(not v["values"] for v in state().values())
        print("PASS upstream invalidation, recovery and independent ROS silence expiry", flush=True)
        assert not node.count_publishers("cmd_vel") and not node.count_publishers("to_can_bus")
        print("PASS no command publishers", flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for p in reversed(processes):
            stop(p)
        for log in logs:
            log.seek(0)
            print(log.read()[-1800:])
            log.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-web-test-") as directory:
        run(Path(directory))
    print("Web monitor integration PASS")
