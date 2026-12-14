#!/usr/bin/env python3
"""隔離vcan専用：単軸受信フィルタ、ROS→HTTP、鮮度・操作禁止を実際のLaunchで確認。"""
import json
import os
import socket
import struct
import subprocess
import time
import urllib.error
import urllib.request

import rclpy
from can_msgs.msg import Frame
from rclpy.qos import QoSProfile, ReliabilityPolicy
from test_pi_ros_receive import peer_config, stop


def run(directory):
    from test_pi_vcan_integration import INTERFACE, preflight
    preflight()
    peer_config()
    for motor, extra, wanted, unwanted in (
        ("c620", [], 0x201, 0x202),
        ("rs06", ["bench_host_id:=0x5a", "bench_speed_range:=15", "bench_report_type:=24"],
         0x1880015A | socket.CAN_EFF_FLAG, 0x0280015A | socket.CAN_EFF_FLAG),
    ):
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        url = f"http://127.0.0.1:{port}"
        ns = f"/bench_{motor}_{os.getpid()}"
        launch = node = bus = None
        with (directory / f"{motor}.log").open("w+") as log:
            try:
                launch = subprocess.Popen(["ros2", "launch", "balancing_bringup", "monitor.launch.py",
                    f"namespace:={ns}", f"can_interface:={INTERFACE}", "web_host:=127.0.0.1",
                    f"web_port:={port}", f"bag_dir:={directory}/bags", f"bench_motor:={motor}",
                    "bench_motor_id:=1", *extra], stdout=log, stderr=subprocess.STDOUT)
                rclpy.init()
                node = rclpy.create_node("bench_test", namespace=ns)
                seen = []
                sub = node.create_subscription(Frame, "from_can_bus", seen.append,
                    QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT))
                bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                bus.bind((INTERFACE,))

                def send(id_):
                    assert bus.send(struct.pack("=IB3x8s", id_, 8, bytes.fromhex("100000008000012C"))) == 16

                def get(path="/api/motor-bench"):
                    with urllib.request.urlopen(url + path, timeout=.5) as response:
                        return json.load(response)

                def until(fn, label, timeout=8):
                    end = time.monotonic() + timeout
                    while time.monotonic() < end:
                        assert launch.poll() is None, label + ": launch exited"
                        rclpy.spin_once(node, timeout_sec=.01)
                        try:
                            result = fn()
                            if result:
                                return result
                        except OSError:
                            pass
                    raise AssertionError(label)

                until(lambda: node.count_publishers("from_can_bus") and get()["quality"] == "unknown", "discovery")
                # 送信するのは隔離試験ハーネスだけ。Web/Launchからの送信経路はない。
                assert not get("/api/operation")["enabled"]
                assert not node.count_publishers("to_can_bus")
                assert not node.count_publishers("motion_frame_candidate")
                assert not node.count_publishers("operation_frame_candidate")
                with urllib.request.urlopen(url + "/motor-bench", timeout=1) as response:
                    assert b"motor_bench.js" in response.read()
                with urllib.request.urlopen(url + "/static/motor_bench.js", timeout=1) as response:
                    assert b"/api/motor-bench" in response.read()
                try:
                    urllib.request.urlopen(urllib.request.Request(url + "/api/motor-bench", data=b"{}"), timeout=1)
                    raise AssertionError("POST allowed")
                except urllib.error.HTTPError as error:
                    assert error.code == 405

                def receive():
                    send(unwanted)
                    send(wanted)
                    state = get()
                    return state if state["quality"] == "fresh" else None
                state = until(receive, "selected motor vcan to HTTP")
                assert state["selection"]["motor"] == motor and state["values"]["motor_id"] == 1
                if motor == "rs06":
                    assert state["values"]["velocity_rad_s"] == -15
                    assert state["values"]["report_type"] == 24
                else:
                    assert state["values"]["angle_raw"] == 4096
                until(lambda: seen, "kernel filtered frames")
                assert all(f.id == (wanted & 0x1FFFFFFF) for f in seen), seen
                until(lambda: get()["quality"] == "stale" and not get()["values"], "silence expires")
                print(f"PASS {motor} selected motor vcan -> HTTP / kernel filter / expiry / no sender", flush=True)
            finally:
                if bus is not None:
                    bus.close()
                if node is not None:
                    node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                stop(launch)
                log.seek(0)
                print(log.read()[-2500:])
    run_estop(directory)


def run_estop(directory):
    """製品Launchの明示C620停止モード。既存DLC0のみ、開始・速度・通常停止は不可。"""
    from test_pi_vcan_integration import INTERFACE
    from balancing_interfaces.srv import Operate
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    ns = f"/bench_estop_{os.getpid()}"
    url = f"http://127.0.0.1:{port}"
    base = ["ros2", "launch", "balancing_bringup", "monitor.launch.py",
        f"namespace:={ns}", f"can_interface:={INTERFACE}", "web_host:=127.0.0.1",
        f"web_port:={port}", f"bag_dir:={directory}/estop-bags", "bench_motor_id:=1",
        f"bench_estop_can_interface:={INTERFACE}"]
    for args, error in [
        (["bench_motor:=rs06", "bench_host_id:=0x5a"], "CAN2 must differ"),
        (["bench_motor:=c620", "web_host:=0.0.0.0"], "loopback only"),
        (["bench_motor:=c620", "physical_operation:=true"], "incompatible with operation test"),
    ]:
        invalid = subprocess.run(base+args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15)
        assert invalid.returncode != 0 and error in invalid.stdout, invalid.stdout
    with (directory / "bench-estop.log").open("w+") as log:
        launch = subprocess.Popen(base+["bench_motor:=c620"], stdout=log, stderr=subprocess.STDOUT)
        node = bus = None
        try:
            rclpy.init()
            node = rclpy.create_node("bench_estop_test", namespace=ns)
            client = node.create_client(Operate, "robot/operate")
            bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            bus.bind((INTERFACE,))
            bus.setblocking(False)
            frames = []

            def pump():
                assert launch.poll() is None, "bench ESTOP launch exited"
                rclpy.spin_once(node, timeout_sec=.01)
                while True:
                    try:
                        ident, size, data = struct.unpack("=IB3x8s", bus.recv(16))
                    except BlockingIOError:
                        break
                    frames.append((ident, data[:size]))

            def until(fn, label, timeout=10):
                end = time.monotonic()+timeout
                while time.monotonic()<end:
                    pump()
                    try:
                        if value := fn():
                            return value
                    except OSError:
                        pass
                raise AssertionError((label, frames))

            def get(path):
                with urllib.request.urlopen(url+path, timeout=.5) as res:
                    return json.load(res)

            def post(op, code, token):
                req = urllib.request.Request(url+"/api/operation/submit",
                    data=json.dumps({"operation":op,"source":0}).encode(),
                    headers={"Content-Type":"application/json","X-Recording-Token":token})
                try:
                    with urllib.request.urlopen(req, timeout=1) as res:
                        assert res.status == code
                        return json.load(res)
                except urllib.error.HTTPError as exc:
                    assert exc.code == code, (exc.code, exc.read())

            status = until(lambda: s if (s:=get("/api/operation"))["ready"] else None, "ESTOP service")
            assert status["scope"]=="bench_estop" and status["allowed_operations"]==[7]
            token=status["token"]
            assert not get("/api/input-test")["enabled"]
            assert get("/api/motor-bench")["selection"]["motor"]=="c620"
            with urllib.request.urlopen(url+"/motor-bench", timeout=1) as res:
                assert b'id="bench-estop"' in res.read()
            with urllib.request.urlopen(url+"/static/bench_estop.js", timeout=1) as res:
                assert b"operation:7" in res.read()
            assert not node.count_publishers("operation_frame_candidate")
            assert not node.count_publishers("motion_frame_candidate")
            assert not node.count_publishers("to_can_bus")
            assert not node.count_subscribers("cmd_vel")
            until(client.service_is_ready, "direct service")
            for op in range(1,7):
                post(op,409,token)
                f=client.call_async(Operate.Request(operation=op,source=0))
                until(f.done,"direct service response")
                assert f.result().submission==Operate.Response.REJECTED
                assert f.result().detail=="bench emergency stop only"
            post(7,403,"invalid")
            assert not frames, frames
            key=post(7,202,token)["id"]
            until(lambda: any(row["id"]==key and row["phase"]=="untracked"
                for row in get("/api/operation")["operations"]), "untracked kernel submission")
            until(lambda: frames, "CAN ESTOP")
            end=time.monotonic()+.5
            while time.monotonic()<end:
                pump()
            assert frames==[(0x0004FC01|socket.CAN_EFF_FLAG,b"")], frames
            print("PASS bench Web ESTOP / explicit scope / direct ROS rejection / exact DLC0 / no replay",flush=True)
        finally:
            if bus is not None: bus.close()
            if node is not None: node.destroy_node()
            rclpy.try_shutdown()
            stop(launch)
            log.seek(0)
            print(log.read()[-4000:])
