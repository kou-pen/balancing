#!/usr/bin/env python3
"""実Web→mux→guard→候補→実vcanを専用名前空間で検証。物理CAN禁止。"""
import json
import os
import signal
import socket
import struct
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path

from test_pi_vcan_integration import INTERFACE, preflight
from test_pi_ros_receive import peer_config, stop


def run(directory):
    preflight()
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from can_msgs.msg import Frame
    from lifecycle_msgs.srv import ChangeState, GetState
    from lifecycle_msgs.msg import State, Transition

    peer_config()
    ns = f"/full_operation_{os.getpid()}"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    node = bus = launch = sender = None
    logs = []

    def spawn(args, name):
        log = (directory / name).open("w+")
        logs.append(log)
        return subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)

    try:
        launch = spawn(["ros2", "launch", "balancing_bringup", "monitor.launch.py",
                        f"namespace:={ns}", f"can_interface:={INTERFACE}",
                        "isolated_operation_test:=true", "web_host:=127.0.0.1",
                        f"web_port:={port}", f"bag_dir:={directory / 'bags'}"], "launch.log")
        # senderは製品Launchではなく、隔離を検証した試験ハーネスだけで接続する。
        package = "ros2_socketcan"
        exe = Path(get_package_prefix(package)) / "lib" / package / "socket_can_sender_node_exe"
        sender = spawn([str(exe), "--ros-args", "-r", f"__ns:={ns}",
                        "-r", "__node:=test_motion_sender", "-p", f"interface:={INTERFACE}",
                        "-p", "enable_can_fd:=false", "-p", "enable_frame_loopback:=true",
                        "-r", "to_can_bus:=motion_frame_candidate"], "sender.log")
        rclpy.init()
        node = rclpy.create_node("test", namespace=ns)
        bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        bus.bind((INTERFACE,))
        bus.setblocking(False)
        frames, candidates, operations = [], [], []
        subs = [
            node.create_subscription(Frame, "motion_frame_candidate", candidates.append, 10),
            node.create_subscription(Frame, "operation_frame_candidate", operations.append, 10),
        ]

        def pump():
            assert launch.poll() is None and sender.poll() is None, "child exited"
            rclpy.spin_once(node, timeout_sec=.005)
            while True:
                try:
                    ident, size, data = struct.unpack("=IB3x8s", bus.recv(16))
                    frames.append((ident, data[:size]))
                except BlockingIOError:
                    break

        def until(fn, label, seconds=8):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pump()
                try:
                    result = fn()
                    if result:
                        return result
                except OSError:
                    pass
            raise AssertionError(f"{label}: frames={frames}, candidates={len(candidates)}, operations={len(operations)}")

        def drain(seconds=.15):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pump()

        def get(path):
            with urllib.request.urlopen(url + path, timeout=.5) as response:
                return json.load(response)

        def post(path, body, expected=200):
            req = urllib.request.Request(url + path, data=json.dumps(body).encode(),
                        headers={"Content-Type":"application/json", "X-Recording-Token":token})
            try:
                with urllib.request.urlopen(req, timeout=1) as response:
                    assert response.status == expected
                    return json.load(response)
            except urllib.error.HTTPError as exc:
                assert exc.code == expected, (exc.code, exc.read())

        def send(ident, payload):
            assert bus.send(struct.pack("=IB3x8s", ident | socket.CAN_EFF_FLAG,
                                        len(payload), payload.ljust(8, b"\0"))) == 16

        def report(power, robot, seq, source=1):
            send(0x0840BC03, struct.pack(">BBHHH", power, 0, 0, seq, 0))
            send(0x0CC04C01, struct.pack(">BBHHH", robot, source, 0, 0, 0))
            until(lambda: (s:=get("/api/state"))["power"]["quality"] == "fresh" and
                  s["power"]["values"]["sequence"] == seq and s["robot"]["quality"] == "fresh" and
                  s["robot"]["values"]["state"] == robot, "state report", .5)

        life = node.create_client(ChangeState, "test_motion_sender/change_state")
        until(life.service_is_ready, "sender discovery", 12)
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            req = ChangeState.Request()
            req.transition.id = transition
            future = life.call_async(req)
            until(future.done, "sender lifecycle")
            assert future.result().success
        receiver = node.create_client(GetState, "socket_can_receiver/get_state")
        until(receiver.service_is_ready, "receiver discovery", 12)
        end = time.monotonic() + 12
        while True:
            future = receiver.call_async(GetState.Request())
            until(future.done, "receiver state")
            if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                break
            assert time.monotonic() < end
        status = until(lambda: s if (s:=get("/api/operation"))["ready"] else None, "HTTP ready")
        token = status["token"]
        assert get("/api/input-test")["enabled"]
        until(lambda: node.count_publishers("cmd_vel_manual") == 1 and
              node.count_subscribers("cmd_vel_manual") == 1 and
              node.count_publishers("cmd_vel") == 1 and
              node.count_subscribers("cmd_vel") == 1 and
              node.count_subscribers("motion_frame_candidate") >= 2, "full graph", 12)
        drain(1.0)

        # HTTP明示操作の候補と応答照合。ここではoperation senderを接続せず観測する。
        report(0, 0, 70)
        key = post("/api/operation/submit", {"operation":1,"source":0}, 202)["id"]
        until(lambda: len(operations) == 1, "web power candidate")
        f = operations[-1]
        assert f.id == 0x0840C801 and f.dlc == 2
        rid = struct.unpack(">H", bytes(f.data[:2]))[0]
        send(0x08408C04, struct.pack(">HHBBBB", rid, 1, 0, 2, 0, 0))
        until(lambda: any(r["id"] == key and r["phase"] == "completed"
                          for r in get("/api/operation")["operations"]), "web result")
        assert not frames
        print("PASS integrated launch HTTP operation -> CAN candidate -> matched response", flush=True)

        # 実vcanで人工ON/BALANCINGを通知し、HTTP正規化入力の実バイトを検証。
        report(2, 2, 71)
        drain(.04)
        session = post("/api/input-test/open", {}, 201)["session"]
        body = {"session":session, "sequence":1, "forward":.5, "turn":-.25}
        post("/api/input-test/update", body)
        until(lambda: len(frames) == 1 and len(candidates) == 1, "HTTP -> vcan motion")
        assert frames == [(0x0880C401 | socket.CAN_EFF_FLAG, struct.pack(">ff", .5, -.5))]
        assert bytes(candidates[0].data) == frames[0][1]
        post("/api/input-test/update", body, 409)
        post("/api/input-test/release", {"session":session})
        drain(.25)
        assert len(frames) == 1 and len(candidates) == 1
        assert not get("/api/input-test")["active"]
        # 受信期限後は新しいHTTP入力であっても運動候補を出さない。
        until(lambda: get("/api/state")["robot"]["quality"] == "stale", "stale state")
        session = post("/api/input-test/open", {}, 201)["session"]
        post("/api/input-test/update", {**body,"session":session})
        drain(.2)
        assert len(frames) == 1 and len(candidates) == 1
        print("PASS HTTP -> real mux/guard -> motion candidate -> real vcan; release/stale/no replay", flush=True)

        launch.send_signal(signal.SIGINT)
        assert launch.wait(timeout=20) == 0
        end = time.monotonic() + 5
        while node.count_publishers("cmd_vel_manual") or node.count_publishers("motion_frame_candidate"):
            assert time.monotonic() < end, "managed graph remains"
            rclpy.spin_once(node, timeout_sec=.05)
        with socket.socket() as sock:
            assert sock.connect_ex(("127.0.0.1", port)) != 0
        print("PASS integrated launch shutdown stops Web/mux/guard/receiver", flush=True)
    finally:
        if bus is not None:
            bus.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        stop(sender)
        stop(launch)
        for log in logs:
            log.seek(0)
            print(log.read()[-4000:])
            log.close()
