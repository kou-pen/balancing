"""認定値を人工設定した製品Web/mux/直接SocketCANの隔離試験。実機値ではない。"""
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
    from test_pi_ros_receive import peer_config
    peer_config()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    ns = f"/physical_web_motion_{os.getpid()}"
    url = f"http://127.0.0.1:{port}"
    base = ["ros2", "launch", "balancing_bringup", "monitor.launch.py",
        f"namespace:={ns}", "physical_operation:=true", "physical_web_operation:=true",
        "physical_web_motion:=true", f"can_interface:={INTERFACE}",
        "web_host:=127.0.0.1", f"web_port:={port}", f"bag_dir:={directory / 'bags'}",
        "status_max_age_ms:=1200", "response_max_age_ms:=1000"]
    # 未認定値のままではLaunch自体が起動しない。
    invalid = subprocess.run(base, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15)
    assert invalid.returncode != 0 and "requires explicit robot Web operation and verified motion" in invalid.stdout, invalid.stdout
    with (directory / "motion.log").open("w+") as log:
        launch = subprocess.Popen(base + ["physical_motion_verified:=true",
            "physical_motion_max_speed_mps:=0.8", "physical_motion_max_yaw_rad_s:=1.6",
            "physical_motion_max_age_ms:=200"], stdout=log, stderr=subprocess.STDOUT)
        node = bus = None
        try:
            rclpy.init()
            node = rclpy.create_node("test", namespace=ns)
            bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            bus.bind((INTERFACE,))
            bus.setblocking(False)
            frames = []
            motion_id = 0x0880C401 | socket.CAN_EFF_FLAG

            def pump():
                assert launch.poll() is None, "Web motion launch exited"
                rclpy.spin_once(node, timeout_sec=.005)
                while True:
                    try:
                        ident, size, data = struct.unpack("=IB3x8s", bus.recv(16))
                    except BlockingIOError:
                        break
                    frames.append((ident, data[:size]))

            def until(fn, label, timeout=10):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    pump()
                    try:
                        if value := fn():
                            return value
                    except OSError:
                        pass
                    time.sleep(.005)
                raise AssertionError((label, frames[-10:]))

            def get(path):
                with urllib.request.urlopen(url + path, timeout=.5) as response:
                    return json.load(response)

            def post(path, body, expected=200):
                request = urllib.request.Request(url + path, data=json.dumps(body).encode(),
                    headers={"Content-Type":"application/json", "X-Recording-Token":token})
                try:
                    with urllib.request.urlopen(request, timeout=1) as response:
                        assert response.status == expected
                        return json.load(response)
                except urllib.error.HTTPError as exc:
                    assert exc.code == expected, (exc.code, exc.read())

            def report(ident, payload):
                assert bus.send(struct.pack("=IB3x8s", ident | socket.CAN_EFF_FLAG, len(payload),
                    payload.ljust(8, b"\0"))) == 16

            seq = 0
            def reports(state):
                nonlocal seq
                seq += 1
                report(0x0840BC03, struct.pack(">BBHHH", 2, 0, 0, seq, 0))
                report(0x0CC04C01, struct.pack(">BBHHH", state, 1, 0, 0, 0))

            def observed(state):
                reports(state)
                s = get("/api/state")
                return s["power"]["quality"] == s["robot"]["quality"] == "fresh" and s["robot"]["values"]["state"] == state

            status = until(lambda: s if (s := get("/api/input-test"))["enabled"] else None, "input API")
            assert status["scope"] == "physical" and status["speed_mps"] == .8
            assert status["yaw_rad_s"] == 1.6 and status["age_ms"] == 200
            token = status["token"]
            until(lambda: get("/api/operation")["ready"] and
                node.count_publishers("cmd_vel_manual") == 1 and node.count_subscribers("cmd_vel_manual") == 1 and
                node.count_publishers("cmd_vel") == 1 and node.count_subscribers("cmd_vel") == 1,
                "manual mux and service discovery")
            assert not node.count_publishers("operation_frame_candidate")
            assert not node.count_publishers("motion_frame_candidate")
            assert not node.count_publishers("to_can_bus")

            def open_session():
                return post("/api/input-test/open", {}, 201)["session"]

            def update(key, sequence, forward, turn, expected=200):
                return post("/api/input-test/update", {"session":key, "sequence":sequence,
                    "forward":forward, "turn":turn}, expected)

            def wait_motion(payload, before):
                until(lambda: (motion_id, payload) in frames[before:], "motion frame", .18)

            zero = struct.pack(">ff", 0, 0)
            nonzero = struct.pack(">ff", .4, -.4)
            until(lambda: observed(0), "DISARMED reports")
            # 発行者・購読者の数だけではmux経由の接続完了を保証しない。以降は一枚ごとの到達を
            # 検査するので、先に中立だけを繰り返し送り、経路が通ることを確認する。
            key = open_session()
            sequence, next_neutral = 0, 0.0
            def neutral_arrived():
                nonlocal sequence, next_neutral
                if time.monotonic() >= next_neutral:
                    sequence += 1
                    update(key, sequence, 0, 0)
                    next_neutral = time.monotonic() + .05
                return any(i == motion_id for i, _ in frames)
            until(neutral_arrived, "motion path carries a frame")
            assert all(d == zero for i, d in frames if i == motion_id)
            post("/api/input-test/release", {"session":key})
            end = time.monotonic() + .3
            while time.monotonic() < end:
                pump()
            until(lambda: observed(0), "DISARMED reports after path check")
            key = open_session()
            update(key, 1, .5, 0, 409)
            before = len(frames)
            update(key, 1, 0, 0)
            wait_motion(zero, before)
            update(key, 2, .5, -.25, 409)
            assert not get("/api/input-test")["active"]
            update(key, 3, 0, 0, 409)

            until(lambda: observed(2), "BALANCING reports")
            # 新セッションは中立から。既存C++の状態境界・上限を独立に通る。
            key = open_session()
            before = len(frames)
            update(key, 1, 0, 0)
            wait_motion(zero, before)
            before = len(frames)
            update(key, 2, .5, -.25)
            wait_motion(nonzero, before)
            before = len(frames)
            post("/api/input-test/release", {"session":key})
            wait_motion(zero, before)
            update(key, 3, .5, 0, 409)
            before = len(frames)
            end = time.monotonic() + .25
            while time.monotonic() < end:
                pump()
            assert not frames[before:], "unexpected replay"

            # 入力途絶も一回のゼロで終了。旧入力の再生・旧sessionの復帰なし。
            until(lambda: observed(2), "fresh balancing")
            key = open_session()
            before = len(frames)
            update(key, 1, 0, 0)
            wait_motion(zero, before)
            before = len(frames)
            update(key, 2, .5, -.25)
            wait_motion(nonzero, before)
            before = len(frames)
            until(lambda: (motion_id, zero) in frames[before:], "expiry zero", .5)
            assert not get("/api/input-test")["active"]
            update(key, 3, .5, 0, 409)

            # HTTP停止受付は旧手動sessionを取消す。C++も停止を独立に処理する。
            until(lambda: observed(2), "fresh balancing before stop")
            key = open_session()
            before = len(frames)
            update(key, 1, 0, 0)
            wait_motion(zero, before)
            before = len(frames)
            update(key, 2, .5, -.25)
            wait_motion(nonzero, before)
            post("/api/operation/submit", {"operation":4, "source":0}, 202)
            assert not get("/api/input-test")["active"]
            update(key, 3, .5, 0, 409)
            until(lambda: any(i == (0x0480C403 | socket.CAN_EFF_FLAG) for i, d in frames), "DISARM")
            before = len(frames)
            end = time.monotonic() + .25
            while time.monotonic() < end:
                pump()
            assert all(i != motion_id or d == zero for i,d in frames[before:])
            print("PASS physical Web motion / explicit limits / mux / neutral / state gate / release / expiry / stop / no replay", flush=True)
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
            print(log.read()[-4000:])
