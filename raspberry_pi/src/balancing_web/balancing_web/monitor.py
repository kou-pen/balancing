"""ROS購読・HTTP・記録受付。操作は明示的なloopback起動時のみ。"""
import argparse
import ipaddress
import re
import threading
import secrets
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from balancing_interfaces import msg
from flask import Flask, jsonify, render_template, request, abort
from werkzeug.serving import make_server, WSGIRequestHandler

from .state import MonitorState
from .recorder import Recorder
from .operation_test import OperationTest, STOP
from balancing_interfaces.srv import Operate
from .manual_input_test import ManualInputTest, PhysicalMotionLimits
from .motor_feedback import BenchSelection
from .bench_monitor import BenchMonitorState
from .six_axis_monitor import SixAxisSelection, SixAxisMonitorState


class MonitorRequestHandler(WSGIRequestHandler):
    # 未完了HTTPヘッダで無期限に接続を占有しない。
    timeout = 2


class MonitorNode(Node):
    """ROS側の型・QoSを受信ノードと揃える。publisher/service/clientなし。"""

    def __init__(self, state, recorder, bench=None, six_axis=None):
        super().__init__("balancing_web_monitor")
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
        for key, topic, typ in (
            ("power", "power/status", msg.PowerStatus),
            ("robot", "robot/status", msg.RobotStatus),
            ("attitude", "robot/attitude", msg.AttitudeAngle),
            ("attitude_rate", "robot/attitude_rate", msg.AttitudeRate),
            ("yaw_rate", "robot/yaw_rate", msg.YawRate),
            ("chassis", "robot/chassis", msg.ChassisState),
            ("wheel_state", "robot/wheel_state", msg.WheelState),
            ("leg_left", "robot/leg_left", msg.LegState),
            ("leg_right", "robot/leg_right", msg.LegState),
            ("control_target", "robot/control_target", msg.ControlTarget),
        ):
            self.create_subscription(typ, topic, lambda m, k=key: state.update(k, m),
                                     reliable if key in ("power", "robot") else best_effort)

        if bench is not None:
            from can_msgs.msg import Frame
            # 受信購読だけ。通常監視のCANフィルタや送信候補は変えない。
            self.create_subscription(Frame, "from_can_bus", bench.update, QoSProfile(
                depth=64, reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE))

        if six_axis is not None:
            from can_msgs.msg import Frame
            # 物理バス由来をtopicで保持する。別バスへの流用・送信はしない。
            for bus in (1, 2):
                self.create_subscription(Frame, f"bench/can{bus}/from_can_bus",
                    lambda frame, b=bus: six_axis.update(b, frame), QoSProfile(
                        depth=64, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE))

        self.create_timer(0.5, lambda: recorder.update_graph({
            name: types for name, types in self.get_topic_names_and_types()
            if self.count_publishers(name) > 0}))


def create_app(state, recorder, operation=None, manual_input=None, *, allow_lan=False, bench=None, six_axis=None, motion_limits=None):
    """状態取得・記録受付・明示試験モードの操作受付。"""
    if bench is not None and six_axis is not None:
        raise ValueError("single and six-axis observation are exclusive")
    # LAN禁止を先に判定し、操作オブジェクトを参照する前に拒否する。
    if allow_lan and (operation is not None or manual_input is not None):
        raise ValueError("test controls require loopback")
    bench_view = bench is not None or six_axis is not None
    bench_estop = getattr(operation, "scope", None) == "bench_estop"
    if bench_view and (manual_input is not None or (operation is not None and not bench_estop)):
        raise ValueError("bench observation is incompatible with operation tests")
    if bench_estop and not bench_view:
        raise ValueError("bench ESTOP requires a bench observation")
    if motion_limits is not None and (manual_input is None or operation is None or
                                      operation.snapshot().get("scope") != "robot"):
        raise ValueError("physical motion requires explicit robot operation and manual input")
    app = Flask(__name__)
    app.config["MAX_CONTENT_LENGTH"] = 65536
    token = secrets.token_urlsafe(32)
    mdns_local = re.compile(
        r"[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?(?:\.[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?)*\.local"
    )

    @app.before_request
    def local_only():
        # 通常監視は同一LANのIPアドレスから直接利用する。
        # 試験操作だけは従来のloopbackに限定し、LANへ公開しない。
        host = request.host.split(":")[0]
        if not allow_lan:
            if request.remote_addr != "127.0.0.1" or host not in ("127.0.0.1", "localhost"):
                abort(403)
        elif host == "localhost":
            if request.remote_addr != "127.0.0.1":
                abort(403)
        else:
            # IPv4アドレスまたは同一LAN内の.local mDNSホスト名に絞り、外部DNS名は拒否する。
            try:
                ipaddress.IPv4Address(host)
            except ValueError:
                if len(host) > 253 or not mdns_local.fullmatch(host.lower()):
                    abort(403)
        if request.method == "POST" and request.path.startswith(("/api/recording/", "/api/operation/", "/api/input-test/")):
            origin = request.headers.get("Origin")
            if (origin is not None and origin != request.host_url.rstrip("/")) or not secrets.compare_digest(
                    request.headers.get("X-Recording-Token", ""), token):
                abort(403)


    @app.after_request
    def headers(response):
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        return response

    @app.get("/")
    def index():
        return render_template("index.html", bench_enabled=bench is not None, six_axis_enabled=six_axis is not None)

    @app.get("/motor-bench")
    def motor_bench():
        if bench is None:
            abort(404)
        return render_template("motor_bench.html", bench_estop=bench_estop)

    @app.get("/api/motor-bench")
    def motor_bench_state():
        if bench is None:
            abort(404)
        return jsonify(bench.snapshot())

    @app.get("/six-axis-monitor")
    def six_axis_page():
        if six_axis is None:
            abort(404)
        return render_template("six_axis_monitor.html", bench_estop=bench_estop)

    @app.get("/api/six-axis-monitor")
    def six_axis_state():
        if six_axis is None:
            abort(404)
        return jsonify(six_axis.snapshot())

    @app.get("/api/state")
    def status():
        return jsonify(state.snapshot())

    @app.get("/api/recording")
    def recording():
        return jsonify(**recorder.snapshot(), token=token)

    @app.post("/api/recording/start")
    def recording_start():
        body = request.get_json(silent=True)
        if not isinstance(body, dict) or set(body) != {"mode", "topics"}:
            return jsonify(error="invalid request"), 400
        try:
            recorder.start(body["mode"], body["topics"])
        except ValueError as exc:
            return jsonify(error=str(exc)), 409
        return jsonify(accepted=True), 202

    @app.post("/api/recording/stop")
    def recording_stop():
        try:
            recorder.stop()
        except ValueError as exc:
            return jsonify(error=str(exc)), 409
        return jsonify(accepted=True), 202

    @app.get("/api/operation")
    def operation_status():
        return jsonify(**(operation.snapshot() if operation is not None else
                          {"enabled": False, "ready": False, "operations": []}), token=token if operation is not None else None)

    @app.post("/api/operation/submit")
    def operation_submit():
        if operation is None:
            return jsonify(error="operation disabled"), 403
        body = request.get_json(silent=True)
        if not isinstance(body, dict) or set(body) != {"operation", "source"}:
            return jsonify(error="invalid request"), 400
        try:
            # 停止要求がC++側で拒否・未確認でも、このWebからの旧手動入力は停止する。
            if motion_limits is not None and type(body["operation"]) is int and (
                    body["operation"] in STOP or body["operation"] == Operate.Request.SELECT_SOURCE):
                manual_input.cancel()
            key = operation.submit(body["operation"], body["source"])
        except ValueError as exc:
            return jsonify(error=str(exc)), 409
        return jsonify(id=key, accepted=True), 202

    @app.get("/api/input-test")
    def input_status():
        snapshot = manual_input.snapshot() if manual_input is not None else {"enabled": False, "active": False, "value": None}
        if motion_limits is not None:
            snapshot.update(scope="physical", speed_mps=motion_limits.speed_mps,
                            yaw_rad_s=motion_limits.yaw_rad_s, age_ms=motion_limits.age_ms)
        return jsonify(**snapshot, token=token if manual_input is not None else None)

    @app.post("/api/input-test/<action>")
    def input_action(action):
        if manual_input is None:
            return jsonify(error="input test disabled"), 403
        body = request.get_json(silent=True)
        if not isinstance(body, dict):
            return jsonify(error="invalid request"), 400
        try:
            if action == "open" and not body:
                return jsonify(session=manual_input.open()), 201
            if action == "update" and set(body) == {"session", "sequence", "forward", "turn"}:
                manual_input.update(**body)
            elif action == "release" and set(body) == {"session"}:
                manual_input.release(body["session"])
            else:
                return jsonify(error="invalid request"), 400
        except ValueError as exc:
            return jsonify(error=str(exc)), 409
        return jsonify(accepted=True)

    return app


def main():
    parser = argparse.ArgumentParser(description="Balancing monitor and recording")
    parser.add_argument("--enable-operation-test", action="store_true")
    parser.add_argument("--physical-operation-scope", choices=("robot", "power", "stop", "bench_estop"), default=None)
    parser.add_argument("--physical-web-motion", choices=("true", "false"), default="false")
    parser.add_argument("--physical-motion-max-speed-mps", type=float, default=0.)
    parser.add_argument("--physical-motion-max-yaw-rad-s", type=float, default=0.)
    parser.add_argument("--physical-motion-max-age-ms", type=int, default=0)
    parser.add_argument("--enable-input-test", action="store_true")
    parser.add_argument("--enable-input-ros-test", action="store_true")
    parser.add_argument("--host", default="127.0.0.1", help="IPv4 listen address; 0.0.0.0 for trusted LAN")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--status-max-age-ms", type=int, default=500)
    parser.add_argument("--observation-max-age-ms", type=int, default=250)
    parser.add_argument("--response-max-age-ms", type=int, default=500)
    parser.add_argument("--bag-dir", type=Path, default=Path.home() / "balancing-bags")
    parser.add_argument("--six-axis-rs06-ids", default="")
    parser.add_argument("--six-axis-host-id", default="")
    parser.add_argument("--six-axis-speed-ranges", default="")
    parser.add_argument("--bench-motor", choices=("off", "c620", "rs06"), default="off")
    for field in ("motor-id", "host-id", "speed-range", "report-type"):
        parser.add_argument("--bench-" + field, default="")
    # ROS引数はrclpyへ渡し、HTTP引数とは分離する。
    import sys
    from rclpy.utilities import remove_ros_args
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.physical_operation_scope and (args.enable_operation_test or args.enable_input_test or args.enable_input_ros_test):
        parser.error("physical operation is incompatible with artificial input or operation tests")
    motion_limits = None
    if args.physical_web_motion == "true":
        if args.physical_operation_scope != "robot":
            parser.error("physical Web motion requires robot operation scope")
        try:
            motion_limits = PhysicalMotionLimits(args.physical_motion_max_speed_mps,
                args.physical_motion_max_yaw_rad_s, args.physical_motion_max_age_ms)
        except ValueError as exc:
            parser.error(str(exc))
    if args.enable_input_ros_test and not args.enable_input_test:
        parser.error("ROS input test requires --enable-input-test")
    if not all(1 <= value <= 60000 for value in (args.status_max_age_ms,
               args.observation_max_age_ms, args.response_max_age_ms)):
        parser.error("age limits must be 1..60000 ms")
    if not 1 <= args.port <= 65535:
        parser.error("port must be 1..65535")
    try:
        ipaddress.IPv4Address(args.host)
    except ValueError:
        parser.error("--host must be an IPv4 address")
    allow_lan = args.host != "127.0.0.1"
    if allow_lan and (args.enable_operation_test or args.enable_input_test or args.physical_operation_scope):
        parser.error("test controls require --host 127.0.0.1")
    try:
        selection = BenchSelection.from_strings(args.bench_motor, args.bench_motor_id,
            args.bench_host_id, args.bench_speed_range, args.bench_report_type)
    except ValueError as exc:
        parser.error(str(exc))
    try:
        six_selection = (SixAxisSelection.from_strings(args.six_axis_rs06_ids, args.six_axis_host_id, args.six_axis_speed_ranges)
                         if any((args.six_axis_rs06_ids, args.six_axis_host_id, args.six_axis_speed_ranges)) else None)
    except ValueError as exc:
        parser.error(str(exc))
    if selection is not None and six_selection is not None:
        parser.error("single and six-axis observation are exclusive")
    bench_view = selection is not None or six_selection is not None
    if bench_view and (args.enable_operation_test or args.enable_input_test or
                       args.physical_operation_scope not in (None, "bench_estop")):
        parser.error("bench observation is incompatible with operation tests")
    if args.physical_operation_scope == "bench_estop" and not bench_view:
        parser.error("bench ESTOP requires a bench observation")
    rclpy.init(args=sys.argv)
    node = None
    server = None
    worker = None
    recorder = None
    try:
        state = MonitorState(status_limit_us=args.status_max_age_ms * 1000,
                             observation_limit_us=args.observation_max_age_ms * 1000)
        recorder = Recorder(args.bag_dir)
        bench = BenchMonitorState(selection, max_age_ms=args.observation_max_age_ms) if selection else None
        six_axis = SixAxisMonitorState(six_selection, max_age_ms=args.observation_max_age_ms) if six_selection else None
        node = MonitorNode(state, recorder, bench, six_axis)
        # 実機操作でも人工速度publisherを作らない。明示操作だけを同じ照合器へ渡す。
        operation = OperationTest(node, args.response_max_age_ms, scope=args.physical_operation_scope or "test") if (args.enable_operation_test or args.physical_operation_scope) else None
        # LAN向けは監視・記録だけ。試験操作を有効にした場合はloopbackのみ。
        manual_input = ManualInputTest() if args.enable_input_test else None
        if motion_limits is not None:
            def nonzero_allowed():
                # 表示用キャッシュでも旧非ゼロを破棄する。最終判定はC++とF446が独立に行う。
                snapshot = state.snapshot()
                power, robot = snapshot["power"], snapshot["robot"]
                p, r = power["values"], robot["values"]
                ops = operation.snapshot()
                return (power["quality"] == robot["quality"] == "fresh" and
                        p["state"] == msg.PowerStatus.ON and r["state"] == msg.RobotStatus.BALANCING and
                        r["source"] == msg.RobotStatus.CAN_REMOTE and not p["fault_bits"] and not r["fault_bits"] and
                        not p["request_pending"] and not r["request_pending"] and ops["ready"] and
                        not any(row["phase"] in ("queued", "calling", "submitted") for row in ops["operations"]))
            manual_input = motion_limits.input_session(nonzero_allowed)
        if args.enable_input_ros_test or motion_limits is not None:
            from geometry_msgs.msg import TwistStamped
            if node.get_parameter("use_sim_time").value:
                raise ValueError("ROS input requires system time")
            publisher = node.create_publisher(TwistStamped, "cmd_vel_manual", 1)

            def publish_input(stamp, forward, turn):
                # 人工試験の倍率と実機の認定上限を分離する。
                # HTTP受理時のstampを保持し、旧入力の再送は行わない。
                message = TwistStamped()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
                message.header.frame_id = "base_link"
                speed, yaw = motion_limits.scale(forward, turn) if motion_limits is not None else (forward, turn * 2.0)
                message.twist.linear.x = speed
                message.twist.angular.z = yaw
                publisher.publish(message)

            node.create_timer(.01, lambda: manual_input.publish_pending(publish_input))
        server = make_server(args.host, args.port, create_app(state, recorder, operation, manual_input, allow_lan=allow_lan, bench=bench, six_axis=six_axis, motion_limits=motion_limits),
                             threaded=True, request_handler=MonitorRequestHandler)
        server.block_on_close = False
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        node.get_logger().info(f"Monitor and recording: http://{args.host}:{args.port}")
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # HTTP受付停止後、ソケット回収より先に記録終了を確定する。
        try:
            if server is not None and worker is not None and worker.is_alive():
                server.shutdown()
                worker.join(timeout=2)
        finally:
            try:
                if recorder is not None:
                    try:
                        recorder.close(timeout=8)
                    except Exception as exc:
                        if node is not None:
                            node.get_logger().error(f"recorder close failed: {exc}")
                        else:
                            print(f"recorder close failed: {exc}", file=sys.stderr)
            finally:
                if server is not None:
                    server.server_close()
        try:
            if node is not None:
                node.destroy_node()
        finally:
            # SIGINT/SIGTERMでrclpy自身がcontextを終了することがある。
            # ok()とshutdown()を分けると、その間のsignal処理と競合する。
            # context側のlockで終了済み判定と終了を一体化する。
            rclpy.try_shutdown()
