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
from rclpy.qos import QoSProfile, ReliabilityPolicy
from balancing_interfaces.msg import PowerStatus
from test_pi_ros_receive import peer_config, stop


def run(directory, *, isolated_vcan=False):
    if isolated_vcan:
        # 実バスの名前は指定させない。物理CAN・通常ネットワークでは起動前に拒否。
        from test_pi_vcan_integration import INTERFACE, preflight
        preflight()
    peer_config()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        http_port = sock.getsockname()[1]
    ns = f"/monitor_launch_{os.getpid()}"
    url = f"http://127.0.0.1:{http_port}"
    launch = node = bus = None
    with (directory / "launch.log").open("w+") as launch_log:
        try:
            bag_dir = directory / "bags"
            argv = ["ros2", "launch", "balancing_bringup", "monitor.launch.py",
                    f"namespace:={ns}", "web_host:=127.0.0.1", f"web_port:={http_port}",
                    f"bag_dir:={bag_dir}", "status_max_age_ms:=1200",
                    "observation_max_age_ms:=250", "response_max_age_ms:=1000"]
            if isolated_vcan:
                argv.append(f"can_interface:={INTERFACE}")
            # 親環境の古いZenoh設定ファイルを継承せず、Launchのpeer設定を使う。
            env = os.environ.copy()
            env["ZENOH_SESSION_CONFIG_URI"] = str(directory / "nonexistent-session.json5")
            env["ZENOH_ROUTER_CONFIG_URI"] = str(directory / "nonexistent-router.json5")
            launch = subprocess.Popen(argv, env=env, stdout=launch_log, stderr=subprocess.STDOUT)
            rclpy.init()
            node = rclpy.create_node("launch_test", namespace=ns)
            if isolated_vcan:
                from lifecycle_msgs.srv import GetState
                from lifecycle_msgs.msg import State
                lifecycle = node.create_client(GetState, "socket_can_receiver/get_state")
                bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                bus.bind((INTERFACE,))
                pub = None
                raw = []
                raw_sub = node.create_subscription(Frame, "from_can_bus", raw.append,
                    QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT))
            else:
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

            if isolated_vcan:
                until(lifecycle.service_is_ready, "SocketCAN lifecycle discovery", 12)
                # Launch自身の自動activateを待つ。試験クライアントは遷移を要求しない。
                end = time.monotonic() + 12
                while True:
                    future = lifecycle.call_async(GetState.Request())
                    until(future.done, "SocketCAN lifecycle state")
                    if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                        break
                    assert time.monotonic() < end, "receiver not active"
                    time.sleep(.05)
                node.destroy_client(lifecycle)
                until(lambda: node.count_publishers("from_can_bus") > 0 and
                      node.count_subscribers("from_can_bus") > 0 and
                      get("/api/recording")["graph_fresh"], "SocketCAN monitor discovery")
                time.sleep(1)
            else:
                until(lambda: pub.get_subscription_count() > 0 and get("/api/recording")["graph_fresh"],
                      "monitor discovery")
            assert not get("/api/operation")["enabled"]
            assert not node.count_publishers("to_can_bus")
            assert not node.count_publishers("operation_frame_candidate")
            assert not node.count_publishers("motion_frame_candidate")
            assert not node.count_subscribers("cmd_vel")
            assert not node.count_publishers("cmd_vel")
            assert not any(name.endswith("/robot/operate") for name, _ in node.get_service_names_and_types())
            can_nodes = {name for name, namespace in node.get_node_names_and_namespaces()
                         if namespace == ns and "socket_can" in name}
            assert can_nodes == ({"socket_can_receiver"} if isolated_vcan else set()), can_nodes
            assert get("/api/state")["power"]["quality"] == "unknown"
            print("PASS routerless monitor discovery; receiver only" if isolated_vcan else
                  "PASS routerless peer discovery; no operation or physical CAN endpoints", flush=True)

            def send(seq):
                raw = struct.pack(">BBHHH", 2, 0, 0, seq, 0)
                if isolated_vcan:
                    assert bus.send(struct.pack("=IB3x8s", 0x0840BC03 | socket.CAN_EFF_FLAG, 8, raw)) == 16
                else:
                    frame = Frame(id=0x0840BC03, is_extended=True, dlc=8, data=list(raw))
                    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
                    pub.publish(frame)

            send(42)
            until(lambda: (v := get("/api/state")["power"])["quality"] == "fresh"
                  and v["values"]["sequence"] == 42, "CAN to HTTP", .5)
            print("PASS vcan -> actual receiver launch -> HTTP" if isolated_vcan else
                  "PASS actual launch ROS receive -> HTTP", flush=True)

            if isolated_vcan:
                # バスが無通信でもROSノードは状態を周期配信する。最後の値を
                # Webは期限切れを表示し、最後の値を保持する。
                # 500msの旧Web固定値では失効する区間。Launchの1200msが両端に届く。
                time.sleep(.65)
                assert get("/api/state")["power"]["quality"] == "fresh"
                expired = until(lambda: v if (v := get("/api/state")["power"])["quality"] == "stale"
                                else None, "vcan status expires on HTTP", 3)
                assert expired["values"]["sequence"] == 42, expired
                # 新規フレームだけで復帰することを実バス経由で確認する。
                send(43)
                until(lambda: (v := get("/api/state")["power"])["quality"] == "fresh"
                      and v["values"]["sequence"] == 43, "vcan status recovery on HTTP", .5)
                print("PASS vcan silence expires Web status; fresh frame recovers", flush=True)

                # 1500fps相当の標準C620報告を混載し、kernel filterより後に出ないことを確認。
                raw.clear()
                start = time.monotonic()
                for i in range(150):
                    assert bus.send(struct.pack("=IB3x8s", 0x200+(i%3), 8, bytes(8))) == 16
                    if i % 15 == 0:
                        send(43)
                    target = start+(i+1)/1500
                    time.sleep(max(0, target-time.monotonic()))
                send(44)
                until(lambda: (v := get("/api/state")["power"])["quality"] == "fresh"
                      and v["values"]["sequence"] == 44 and any(f.id == 0x0840BC03 for f in raw),
                      "filtered mixed bus traffic", 2)
                assert all(f.is_extended or f.is_error for f in raw), raw
                print("PASS launch kernel filters exclude C620 standard traffic", flush=True)
                # vcanへの人工Bus-Off error frame。物理バスは開かない。
                assert bus.send(struct.pack("=IB3x8s", 0x20000040, 8, bytes(8))) == 16
                until(lambda: any(f.is_error for f in raw), "CAN error frame forwarded", 2)
                until(lambda: get("/api/state")["power"]["quality"] == "stale", "CAN error invalidation", .5)
                send(45)
                until(lambda: (v := get("/api/state")["power"])["quality"] == "fresh"
                      and v["values"]["sequence"] == 45, "CAN error recovery", 2)
                print("PASS vcan CAN error delivery and observation recovery", flush=True)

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
            for seq in range(44, 64):
                send(seq)
                time.sleep(.03)
            # Launch全体をSIGINT終了。Webのfinallyが独立recorderを閉じることを検証。
            # 不完全HTTPヘッダを保持したまま終了してもbagを確定する。
            with socket.create_connection(("127.0.0.1", http_port), timeout=1) as incomplete:
                incomplete.sendall(b"GET /api/state HTTP/1.1\r\nHost: localhost\r\n")
                time.sleep(.1)
                launch.send_signal(signal.SIGINT)
                assert launch.wait(timeout=18) == 0, "launch shutdown with incomplete HTTP"
            # Launchの終了0に加え、Web自身の正常終了を確認する。
            launch_log.seek(0)
            output = launch_log.read()
            assert any(" [monitor-" in line and "process has finished cleanly" in line
                       for line in output.splitlines()), output[-6000:]
            assert "rcl_shutdown already called" not in output, output[-6000:]
            assert (path / "metadata.yaml").is_file()
            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                        rosbag2_py.ConverterOptions("", ""))
            values = []
            while reader.has_next():
                name, raw, _ = reader.read_next()
                if name == topic:
                    values.append(deserialize_message(raw, PowerStatus))
            assert any(m.has_sample and m.sequence >= 44 for m in values), "record payload missing"
            # Webは閉じ、CAN側publisherもgraphから消えることを確認。
            end = time.monotonic() + 5
            while node.count_publishers("power/status") > 0 or (isolated_vcan and node.count_publishers("from_can_bus") > 0):
                assert time.monotonic() < end, "receiver still present"
                rclpy.spin_once(node, timeout_sec=.05)
            with socket.socket() as sock:
                assert sock.connect_ex(("127.0.0.1", http_port)) != 0, "HTTP still listening"
            print("PASS launch shutdown finalizes MCAP and stops managed nodes", flush=True)
        finally:
            if bus is not None:
                bus.close()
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
            assert "SocketCAN receiver configure failed" in output or "SocketCAN receiver exited" in output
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
