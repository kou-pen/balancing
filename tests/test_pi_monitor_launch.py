#!/usr/bin/env python3
"""監視用Launchを実行し、ROS→HTTPと終了時の記録確定を確認する。実CANなし。"""
import json
import os
import signal
import socket
import struct
import subprocess
import tempfile
import time
import urllib.request
from pathlib import Path

import rclpy
import rosbag2_py
from can_msgs.msg import Frame
from rclpy.serialization import deserialize_message
from balancing_interfaces.msg import PowerStatus
from test_pi_ros_receive import peer_config, stop


def run(directory):
    peer_config()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        http_port = sock.getsockname()[1]
    ns = f"/monitor_launch_{os.getpid()}"
    url = f"http://127.0.0.1:{http_port}"
    launch = node = None
    with (directory / "launch.log").open("w+") as launch_log:
        try:
            bag_dir = directory / "bags"
            launch = subprocess.Popen(["ros2", "launch", "balancing_bringup", "monitor.launch.py",
                                       f"namespace:={ns}", "web_host:=127.0.0.1", f"web_port:={http_port}", f"bag_dir:={bag_dir}"],
                                      stdout=launch_log, stderr=subprocess.STDOUT)
            rclpy.init()
            node = rclpy.create_node("launch_test", namespace=ns)
            pub = node.create_publisher(Frame, "from_can_bus", 10)

            def until(fn, label, timeout=10):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    assert launch.poll() is None, label + ": launch exited"
                    rclpy.spin_once(node, timeout_sec=.01)
                    try:
                        value = fn()
                        if value:
                            return value
                    except OSError:
                        pass
                    time.sleep(.01)
                raise AssertionError(label)

            def get(path):
                with urllib.request.urlopen(url + path, timeout=.5) as response:
                    return json.load(response)

            until(lambda: pub.get_subscription_count() > 0 and get("/api/recording")["graph_fresh"],
                  "monitor discovery")
            assert not get("/api/operation")["enabled"]
            assert not node.count_publishers("to_can_bus")
            assert not node.count_publishers("operation_frame_candidate")
            assert not node.count_publishers("cmd_vel")
            assert not any(name.endswith("/robot/operate") for name, _ in node.get_service_names_and_types())
            assert not any("socket_can" in name for name, _ in node.get_node_names_and_namespaces())
            assert get("/api/state")["power"]["quality"] == "unknown"
            print("PASS routerless peer discovery; no operation or physical CAN endpoints", flush=True)

            def send(seq):
                raw = struct.pack(">BBHHH", 2, 0, 0, seq, 0)
                frame = Frame(id=0x0840BC03, is_extended=True, dlc=8, data=list(raw))
                frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
                pub.publish(frame)

            send(42)
            until(lambda: (v := get("/api/state")["power"])["quality"] == "fresh"
                  and v["values"]["sequence"] == 42, "CAN to HTTP", .5)
            print("PASS actual launch ROS receive -> HTTP", flush=True)

            topic = ns + "/power/status"
            status = until(lambda: s if topic in (s := get("/api/recording"))["available"] else None,
                           "record graph")
            body = json.dumps({"mode": "selected", "topics": [topic]}).encode()
            req = urllib.request.Request(url + "/api/recording/start", data=body,
                                         headers={"Content-Type": "application/json",
                                                  "X-Recording-Token": status["token"]})
            with urllib.request.urlopen(req, timeout=2) as response:
                assert response.status == 202
            running = until(lambda: s if (s := get("/api/recording"))["phase"] == "running" else None,
                            "bag start")
            path = Path(running["path"])
            assert path.parent == bag_dir
            until(lambda: node.count_subscribers("power/status") >= 2, "recorder discovery")
            for seq in range(43, 63):
                send(seq)
                time.sleep(.03)
            # Launch全体をSIGINT終了。Webのfinallyが独立recorderを閉じることを検証。
            launch.send_signal(signal.SIGINT)
            assert launch.wait(timeout=18) == 0, "launch shutdown"
            assert (path / "metadata.yaml").is_file()
            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                        rosbag2_py.ConverterOptions("", ""))
            values = []
            while reader.has_next():
                name, raw, _ = reader.read_next()
                if name == topic:
                    values.append(deserialize_message(raw, PowerStatus))
            assert any(m.has_sample and m.sequence >= 43 for m in values), "record payload missing"
            # Webは閉じ、CAN側publisherもgraphから消えることを確認。
            end = time.monotonic() + 5
            while node.count_publishers("power/status") > 0:
                assert time.monotonic() < end, "receiver still present"
                rclpy.spin_once(node, timeout_sec=.05)
            with socket.socket() as sock:
                assert sock.connect_ex(("127.0.0.1", http_port)) != 0, "HTTP still listening"
            print("PASS launch shutdown finalizes MCAP and stops both nodes", flush=True)
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            stop(launch)
            for log in (launch_log,):
                log.seek(0)
                print(log.read()[-4000:])


def unavailable_interface(directory):
    # 存在しないインターフェースを明示し、物理CANを開かずconfigure失敗を検証する。
    name = "balnone" + str(os.getpid())[-6:]
    assert name not in {n for _, n in socket.if_nameindex()}
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    env = os.environ.copy()
    # Launch自体がpeer設定を行えることも確認する。
    for key in ("RMW_IMPLEMENTATION", "ZENOH_CONFIG_OVERRIDE", "ZENOH_ROUTER_CHECK_ATTEMPTS",
                "ZENOH_ROUTER_CONFIG_URI", "ZENOH_SESSION_CONFIG_URI"):
        env.pop(key, None)
    env["ROS_DOMAIN_ID"] = "179"
    with (directory / "missing.log").open("w+") as log:
        launch = subprocess.Popen(["ros2", "launch", "balancing_bringup", "monitor.launch.py",
                                   f"can_interface:={name}", "web_host:=127.0.0.1",
                                   f"web_port:={port}", f"bag_dir:={directory}/bags"],
                                  env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            launch.wait(timeout=20)
            log.seek(0)
            output = log.read()
            print(output[-4000:])
            assert "SocketCAN configure failed" in output or "SocketCAN receiver exited" in output
            assert "socket_can_sender" not in output
            assert "Caught exception in launch" not in output
            assert "Error opening CAN receiver" in output
            with socket.socket() as sock:
                assert sock.connect_ex(("127.0.0.1", port)) != 0
        finally:
            stop(launch)
    print("PASS unavailable CAN interface terminates monitor launch; no sender", flush=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-monitor-launch-") as directory:
        run(Path(directory))
    with tempfile.TemporaryDirectory(prefix="balancing-monitor-missing-") as directory:
        unavailable_interface(Path(directory))
    print("Monitor launch integration PASS")
