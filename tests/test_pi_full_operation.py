#!/usr/bin/env python3
"""実Web→操作/速度候補→実vcanを専用名前空間で検証。物理CAN禁止。"""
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


def run(directory, board_executable=None):
    preflight()
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from can_msgs.msg import Frame
    from balancing_interfaces.srv import Operate
    from balancing_interfaces.msg import OperationResult
    from lifecycle_msgs.srv import ChangeState, GetState
    from lifecycle_msgs.msg import State, Transition

    peer_config()
    ns = f"/full_operation_{os.getpid()}"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}"
    node = bus = launch = boards = None
    senders = []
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
        for kind in ("motion", "operation"):
            senders.append(spawn([str(exe), "--ros-args", "-r", f"__ns:={ns}",
                "-r", f"__node:=test_{kind}_sender", "-p", f"interface:={INTERFACE}",
                "-p", "enable_can_fd:=false", "-p", "enable_frame_loopback:=true",
                "-r", f"to_can_bus:={kind}_frame_candidate"], f"{kind}-sender.log"))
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
            assert launch.poll() is None and all(p.poll() is None for p in senders), "child exited"
            rclpy.spin_once(node, timeout_sec=.005)
            while True:
                try:
                    ident, size, data = struct.unpack("=IB3x8s", bus.recv(16))
                    frame = (ident, data[:size])
                    frames.append(frame)
                    if boards is not None:
                        boards.step(frame)
                except BlockingIOError:
                    break
            if boards is not None:
                boards.step()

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
                  s["robot"]["values"]["state"] == robot and
                  s["robot"]["values"]["source"] == source, "state report", .5)

        for kind in ("motion", "operation"):
            life = node.create_client(ChangeState, f"test_{kind}_sender/change_state")
            until(life.service_is_ready, f"{kind} sender discovery", 12)
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = transition
                future = life.call_async(req)
                until(future.done, f"{kind} sender lifecycle")
                assert future.result().success
            node.destroy_client(life)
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
              node.count_subscribers("motion_frame_candidate") == 2 and
              node.count_subscribers("operation_frame_candidate") == 2, "full graph", 12)
        drain(1.0)

        def shutdown_launch():
            launch.send_signal(signal.SIGINT)
            assert launch.wait(timeout=20) == 0
            end = time.monotonic() + 5
            while node.count_publishers("cmd_vel_manual") or node.count_publishers("motion_frame_candidate"):
                assert time.monotonic() < end, "managed graph remains"
                rclpy.spin_once(node, timeout_sec=.05)
            with socket.socket() as sock:
                assert sock.connect_ex(("127.0.0.1", port)) != 0
            print("PASS integrated launch shutdown stops Web/mux/guard/receiver", flush=True)

        if board_executable is not None:
            from pi_three_peer_fixture import Boards, scenario
            boards = Boards(board_executable, directory, bus)
            scenario(boards, get, post, until, drain, frames, operations, candidates,
                     Operate, OperationResult)
            shutdown_launch()
            return

        q = Operate.Request
        def row(key):
            return next((r for r in get("/api/operation")["operations"] if r["id"] == key), {})
        def phase(key, name, seconds=2):
            return until(lambda: r if (r:=row(key)).get("phase")==name else None,
                         f"operation {key} {name}", seconds)
        def submit(op, source=0):
            return post("/api/operation/submit", {"operation":op,"source":source}, 202)["id"]
        def operation(op, ident, source=0, tracked=True):
            # HTTP受付だけでは成功と見なさず、独立RAW socketの実CANバイトを照合。
            before, observed = len(frames), len(operations)
            key = submit(op, source)
            r = phase(key, "submitted" if tracked else "untracked")
            rid = r["request_id"]
            payload = struct.pack(">H", rid) if tracked else b""
            if op == q.SELECT_SOURCE:
                payload += bytes([source])
            until(lambda: len(frames)>before and len(operations)>observed, "actual HTTP operation TX")
            assert frames[before:] == [(ident | socket.CAN_EFF_FLAG, payload)], frames[before:]
            assert len(operations)==observed+1
            f=operations[-1]
            assert f.id==ident and f.is_extended and not f.is_rtr and not f.is_error
            assert f.dlc==len(payload) and bytes(f.data[:f.dlc])==payload
            return key, rid
        def ack(op, rid, state, result=0):
            power = op in (q.POWER_ON,q.POWER_OFF)
            send(0x08408C04 if power else 0x08804C06,
                 struct.pack(">HHBBBB", rid, op if power else op-1, result, state, 0, 0))
        def matched(key):
            r=phase(key,"completed")
            assert r["completion"]==OperationResult.MATCHED and r["wire_result"]==OperationResult.ACCEPTED
        def stale():
            return until(lambda: get("/api/state")["power"]["quality"]!="fresh" and
                         get("/api/state")["robot"]["quality"]!="fresh", "invalidate old state")

        # 不明状態のARMは拒否され、実vcanに何も送られない。
        phase(submit(q.ARM), "rejected")
        drain(.05)
        assert not frames and not operations
        report(0,0,70,source=0)
        key,rid=operation(q.POWER_ON,0x0840C801)
        # 同番号・別種別や異番号の応答では完了しない。
        ack(q.POWER_OFF,rid,0)
        ack(q.POWER_ON,rid+1,2)
        drain(.08)
        assert row(key)["phase"]=="submitted"
        ack(q.POWER_ON,rid,2)
        matched(key)
        stale()
        phase(submit(q.ARM),"rejected")
        print("PASS HTTP POWER_ON -> real vcan -> exact result; acceptance is not ON",flush=True)

        report(2,0,71,source=0)
        phase(submit(q.ARM),"rejected")
        key,rid=operation(q.SELECT_SOURCE,0x0880C405,source=1)
        ack(q.SELECT_SOURCE,rid,0)
        matched(key)
        stale()
        report(2,0,72)
        arm,arid=operation(q.ARM,0x0880C402)
        disarm,drid=operation(q.DISARM,0x0480C403)
        assert phase(arm,"completed")["completion"]==OperationResult.CANCELLED
        ack(q.ARM,arid,1)
        ack(q.DISARM,drid,0)
        matched(disarm)
        assert row(arm)["completion"]==OperationResult.CANCELLED
        # 鮮度喪失後も停止操作は引渡す。
        stale()
        key,rid=operation(q.POWER_OFF,0x0440C802)
        ack(q.POWER_OFF,rid,0)
        matched(key)
        operation(q.EMERGENCY_STOP,0x0004FC01,tracked=False)
        print("PASS HTTP SELECT_SOURCE / ARM / DISARM / POWER_OFF / DLC0 ESTOP; stop cancels ARM",flush=True)

        report(2,3,73)
        key,rid=operation(q.CLEAR_FAULT,0x0880C404)
        before=len(frames)
        assert phase(key,"completed")["completion"]==OperationResult.TIMEOUT
        ack(q.CLEAR_FAULT,rid,0)
        drain(.12)
        assert len(frames)==before and row(key)["completion"]==OperationResult.TIMEOUT
        print("PASS HTTP CLEAR_FAULT timeout; late response ignored and no retransmit",flush=True)

        # 正常ARM応答だけではBALANCINGにならない。新規状態を受けて速度を許可する。
        report(2,0,74)
        key,rid=operation(q.ARM,0x0880C402)
        ack(q.ARM,rid,1)
        matched(key)
        stale()
        report(2,2,75)
        drain(.04)
        # 以降は操作フレームとは分離して速度送信だけを観測。
        assert len(frames)==len(operations)==8 and not candidates
        frames.clear()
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

        shutdown_launch()
    finally:
        if bus is not None:
            bus.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sender in reversed(senders):
            stop(sender)
        stop(launch)
        for log in logs:
            log.seek(0)
            print(log.read()[-4000:])
            log.close()
        if boards is not None:
            boards.close()
