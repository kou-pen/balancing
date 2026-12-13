"""固定runnerの1 vcanだけで、2系統の受信topicと6軸Webを結合する。
物理2バスを開かない。製品Launchの同一IF拒否も確認する。
"""
import json
import os
import socket
import struct
import subprocess
import time
import urllib.error
import urllib.request

from test_pi_vcan_integration import INTERFACE, preflight


def run(directory):
    preflight()
    import rclpy
    from can_msgs.msg import Frame
    from lifecycle_msgs.srv import ChangeState
    from lifecycle_msgs.msg import Transition
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from test_pi_ros_receive import peer_config, stop
    from balancing_web.six_axis_monitor import SixAxisSelection
    peer_config()
    ns = f"/six_axis_monitor_{os.getpid()}"
    # 製品Launchでは物理バスの同一指定を許さない。試験のために緩和しない。
    invalid = subprocess.run(["ros2", "launch", "balancing_bringup", "six_axis_monitor.launch.py",
        f"can1_interface:={INTERFACE}", f"can2_interface:={INTERFACE}", "rs06_ids:=1,2,3,4",
        "rs06_host_id:=0x5a"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15)
    assert invalid.returncode != 0 and "two distinct explicit CAN interfaces required" in invalid.stdout, invalid.stdout
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    processes, logs = [], []
    node = bus = None

    def start(argv, label):
        log = (directory / f"{label}.log").open("w+")
        logs.append(log)
        proc = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT)
        processes.append(proc)
        return proc

    try:
        cfg = SixAxisSelection.from_strings("1,2,3,4", "0x5a", "15,,50,15")
        # 試験専用：1つの仮想バスを2つの受信フィルタで分ける。
        # 物理バス分離の証明ではない。topicの由来分離は下で別に検査する。
        for n in (1, 2):
            start(["ros2", "run", "ros2_socketcan", "socket_can_receiver_node_exe",
                "--ros-args", "-r", f"__ns:={ns}", "-r", f"__node:=rx{n}",
                "-r", f"from_can_bus:=bench/can{n}/from_can_bus",
                "-p", f"interface:={INTERFACE}", "-p", "use_bus_time:=true",
                "-p", "enable_can_fd:=false", "-p", "warn_on_receive_timeout:=false",
                "-p", f"filters:={cfg.filters(n)}"], f"rx{n}")
        start(["ros2", "run", "balancing_web", "monitor", "--host", "127.0.0.1",
            "--port", str(port), "--bag-dir", str(directory / "bags"), "--observation-max-age-ms", "500",
            "--six-axis-rs06-ids", "1,2,3,4", "--six-axis-host-id", "0x5a",
            "--six-axis-speed-ranges", "15,,50,15", "--ros-args", "-r", f"__ns:={ns}"], "web")
        rclpy.init()
        node = rclpy.create_node("test", namespace=ns)
        seen = {1: [], 2: []}
        subs = [node.create_subscription(Frame, f"bench/can{n}/from_can_bus",
            seen[n].append, QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT))
            for n in (1, 2)]
        bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        bus.bind((INTERFACE,))
        bus.setblocking(False)

        def until(fn, label, timeout=12):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                assert all(p.poll() is None for p in processes), label
                rclpy.spin_once(node, timeout_sec=.01)
                try:
                    if value := fn():
                        return value
                except OSError:
                    pass
            raise AssertionError(label)

        def get(path="/api/six-axis-monitor"):
            with urllib.request.urlopen(url + path, timeout=.5) as response:
                return json.load(response)

        for n in (1, 2):
            client = node.create_client(ChangeState, f"rx{n}/change_state")
            until(client.service_is_ready, "lifecycle discovery")
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                request = ChangeState.Request()
                request.transition.id = transition
                future = client.call_async(request)
                until(future.done, "lifecycle response")
                assert future.result().success
            node.destroy_client(client)
        until(lambda: all(s.get_publisher_count() == 1 for s in subs) and
              all(node.count_subscribers(f"bench/can{n}/from_can_bus") >= 2 for n in (1, 2))
              and get()["fresh_count"] == 0, "six-axis discovery")
        assert not get("/api/operation")["enabled"] and not get("/api/input-test")["enabled"]
        assert not node.count_publishers("to_can_bus") and not node.count_publishers("cmd_vel_manual")
        with urllib.request.urlopen(url + "/six-axis-monitor", timeout=1) as response:
            assert b"six_axis_monitor.js" in response.read()
        try:
            urllib.request.urlopen(urllib.request.Request(url + "/api/six-axis-monitor", data=b"{}"), timeout=1)
            raise AssertionError("POST allowed")
        except urllib.error.HTTPError as exc:
            assert exc.code == 405

        def send(identifier):
            assert bus.send(struct.pack("=IB3x8s", identifier, 8, bytes.fromhex("100000008000012C"))) == 16

        def all_axes():
            for i in range(1, 5):
                send((0x1800005A | (i << 8)) | socket.CAN_EFF_FLAG)
            for i in (1, 2):
                send(0x200+i)
            send(0x203)
            state = get()
            return state if state["fresh_count"] == 6 else None

        state = until(all_axes, "six axes via vcan")
        assert state["axes"]["left_a"]["values"]["velocity_rad_s"] == -15
        assert "velocity_rad_s" not in state["axes"]["left_b"]["values"]
        assert state["axes"]["right_a"]["values"]["velocity_rad_s"] == -50
        until(lambda: all(seen.values()), "kernel filter samples")
        assert all(f.is_extended and ((f.id >> 8) & 255) in (1,2,3,4) for f in seen[1])
        assert all(not f.is_extended and f.id in (0x201,0x202) for f in seen[2])
        # CAN1だけ新しい報告を継続し、CAN2の失効を確認。
        def partial():
            for i in range(1,5):
                send((0x1800005A | (i << 8)) | socket.CAN_EFF_FLAG)
            state = get()
            return state if state["fresh_count"] == 4 and state["axes"]["left_wheel"]["quality"] == "stale" else None
        state = until(partial, "independent wheel expiry")
        assert not state["axes"]["left_wheel"]["values"] and not state["axes"]["right_wheel"]["values"]
        # 受信専用Web・receiverからの送信がないことを観測する。
        try:
            assert not bus.recv(16)
        except BlockingIOError:
            pass
        print("PASS six-axis Web / both filtered topics / independent expiry / no sender / duplicate interface rejected", flush=True)
    finally:
        if bus is not None:
            bus.close()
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
