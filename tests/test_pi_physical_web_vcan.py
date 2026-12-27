#!/usr/bin/env python3
"""製品の明示Webモードを隔離vcanだけで検証する。物理CANは禁止。"""
import json
import os
import signal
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
    from balancing_interfaces.srv import Operate
    from test_pi_ros_receive import peer_config
    peer_config()
    q = Operate.Request
    for mode, scope, allowed in (
        ("physical_operation", "robot", list(range(1, 8))),
        ("physical_power_bench", "power", [1, 2, 4, 7]),
        ("physical_stop_only", "stop", [2, 4, 7]),
    ):
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        url = f"http://127.0.0.1:{port}"
        ns = f"/physical_web_{scope}_{os.getpid()}"
        with (directory / f"{scope}.log").open("w+") as log:
            launch = subprocess.Popen(["ros2", "launch", "balancing_bringup", "monitor.launch.py",
                f"namespace:={ns}", f"{mode}:=true", "physical_web_operation:=true",
                f"can_interface:={INTERFACE}", "web_host:=127.0.0.1", f"web_port:={port}",
                f"bag_dir:={directory / scope}", "status_max_age_ms:=1200",
                "response_max_age_ms:=1000"], stdout=log, stderr=subprocess.STDOUT)
            node = bus = None
            try:
                rclpy.init()
                node = rclpy.create_node("physical_web_test", namespace=ns)
                bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                bus.bind((INTERFACE,))
                bus.setblocking(False)
                frames = []

                def pump():
                    assert launch.poll() is None, "physical Web launch exited"
                    rclpy.spin_once(node, timeout_sec=.01)
                    while True:
                        try:
                            ident, size, data = struct.unpack("=IB3x8s", bus.recv(16))
                        except BlockingIOError:
                            break
                        frames.append((ident, data[:size]))

                def until(fn, label, timeout=12):
                    end = time.monotonic() + timeout
                    while time.monotonic() < end:
                        pump()
                        try:
                            if value := fn():
                                return value
                        except OSError:
                            pass
                        time.sleep(.01)
                    raise AssertionError(label)

                def get(path="/api/operation"):
                    with urllib.request.urlopen(url + path, timeout=.5) as res:
                        return json.load(res)

                def post(op, token, expected=202, origin=None):
                    headers = {"Content-Type":"application/json", "X-Recording-Token":token}
                    if origin:
                        headers["Origin"] = origin
                    req = urllib.request.Request(url + "/api/operation/submit",
                        data=json.dumps({"operation":op,"source":0}).encode(), headers=headers)
                    try:
                        with urllib.request.urlopen(req, timeout=1) as res:
                            assert res.status == expected
                            return json.load(res)
                    except urllib.error.HTTPError as exc:
                        assert exc.code == expected, (exc.code, exc.read())

                def row(key, phase):
                    return next((r for r in get()["operations"] if r["id"] == key and r["phase"] == phase), None)

                def report(ident, payload):
                    assert bus.send(struct.pack("=IB3x8s", ident | socket.CAN_EFF_FLAG,
                        len(payload), payload.ljust(8, b"\0"))) == 16

                state = until(lambda: s if (s := get())["ready"] else None, "Web ready")
                assert state["scope"] == scope and state["allowed_operations"] == allowed
                # サービス発見だけでは受信・状態購読の接続完了を保証しない。
                until(lambda: node.count_publishers("from_can_bus") == 1 and
                      node.count_subscribers("from_can_bus") >= 1 and
                      node.count_publishers("power/status") == 1 and
                      node.count_subscribers("power/status") >= 1, "receive graph ready")
                assert not get("/api/input-test")["enabled"]
                assert not node.count_publishers("operation_frame_candidate")
                assert not node.count_publishers("motion_frame_candidate")
                assert not node.count_publishers("to_can_bus")
                assert not node.count_publishers("cmd_vel_manual")
                token = state["token"]
                post(q.POWER_OFF, "invalid", 403)
                post(q.POWER_OFF, token, 403, "https://invalid.example")
                if scope != "robot":
                    post(q.ARM, token, 409)
                if scope == "stop":
                    post(q.POWER_ON, token, 409)
                if scope == "robot":
                    key = post(q.ARM, token)["id"]
                    until(lambda: row(key, "rejected"), "unobserved ARM rejected")
                assert not frames
                if scope == "power":
                    # 実基板と同じく状態報告を周期的に送る人工対向局。
                    # 起動直後の一枚の欠落を製品異常とせず、明示操作前に新規OFFを観測する。
                    next_report = 0.0
                    sequence = 0
                    def fresh_off():
                        nonlocal next_report, sequence
                        now = time.monotonic()
                        if now >= next_report:
                            sequence += 1
                            report(0x0840BC03, struct.pack(">BBHHH", 0, 0, 0, sequence, 0))
                            next_report = now + .1
                        power = get("/api/state")["power"]
                        return power["quality"] == "fresh" and power["values"]["state"] == 0
                    until(fresh_off, "fresh F303 OFF")
                    # ここから状態報告を止め、応答だけでONを捏造しないことを検査する。
                    key = post(q.POWER_ON, token)["id"]
                    result = until(lambda: row(key, "submitted"), "power ON submitted")
                    until(lambda: len(frames) == 1, "power ON frame")
                    rid = result["request_id"]
                    assert frames == [(0x0840C801 | socket.CAN_EFF_FLAG, struct.pack(">H", rid))]
                    report(0x08408C04, struct.pack(">HHBBBB", rid, 1, 0, 2, 0, 0))
                    assert until(lambda: row(key, "completed"), "power terminal")["wire_result"] == 0
                    assert get("/api/state")["power"]["values"]["state"] != 2
                    frames.clear()
                # 発行者・購読者の数だけでは受信経路の接続完了を保証しない。以降の応答は一枚だけなので、
                # 電源・運転状態に影響しない姿勢報告が実際に届くことを先に確認する。
                next_attitude = 0.0
                def attitude_received():
                    nonlocal next_attitude
                    if time.monotonic() >= next_attitude:
                        report(0x0CC04C02, struct.pack(">ff", 0, 0))
                        next_attitude = time.monotonic() + .1
                    return get("/api/state")["attitude"]["quality"] == "fresh"
                until(attitude_received, "receive path carries a frame")
                key = post(q.POWER_OFF, token)["id"]
                result = until(lambda: row(key, "submitted"), "stop submitted")
                until(lambda: len(frames) == 1, "stop frame")
                rid = result["request_id"]
                assert frames == [(0x0440C802 | socket.CAN_EFF_FLAG, struct.pack(">H", rid))]
                report(0x08408C04, struct.pack(">HHBBBB", rid, 2, 0, 0, 0, 0))
                assert until(lambda: row(key, "completed"), "stop terminal")["completion"] == 1
                key = post(q.EMERGENCY_STOP, token)["id"]
                until(lambda: row(key, "untracked"), "ESTOP submitted")
                until(lambda: len(frames) == 2, "ESTOP frame")
                assert frames[-1] == (0x0004FC01 | socket.CAN_EFF_FLAG, b"")
                end = time.monotonic() + .25
                while time.monotonic() < end:
                    pump()
                assert len(frames) == 2, "unexpected retransmission"
                print(f"PASS physical Web {scope}: scope / exact direct vcan / terminal / no motion or replay", flush=True)
            finally:
                if bus is not None:
                    bus.close()
                if node is not None:
                    node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                if launch.poll() is None:
                    launch.send_signal(signal.SIGINT)
                    try:
                        launch.wait(timeout=18)
                    except subprocess.TimeoutExpired:
                        launch.kill()
                        launch.wait()
                log.seek(0)
                print(log.read()[-2500:])
