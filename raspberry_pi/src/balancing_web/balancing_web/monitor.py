"""読み取り専用ROS購読とHTTP。操作・記録機能は別工程。"""
import argparse
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from balancing_interfaces import msg
from flask import Flask, jsonify, render_template
from werkzeug.serving import make_server

from .state import MonitorState


class MonitorNode(Node):
    """ROS側の型・QoSを受信ノードと揃える。publisher/service/clientなし。"""

    def __init__(self, state):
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


def create_app(state):
    """HTTPは最新のコピーだけを返す。ブラウザからROSへの書込み経路はない。"""
    app = Flask(__name__)

    @app.after_request
    def headers(response):
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        return response

    @app.get("/")
    def index():
        return render_template("index.html")

    @app.get("/api/state")
    def status():
        return jsonify(state.snapshot())

    return app


def main():
    parser = argparse.ArgumentParser(description="Read-only balancing monitor (loopback only)")
    parser.add_argument("--port", type=int, default=8080)
    # ROS引数はrclpyへ渡し、HTTP引数とは分離する。
    import sys
    from rclpy.utilities import remove_ros_args
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not 1 <= args.port <= 65535:
        parser.error("port must be 1..65535")
    rclpy.init(args=sys.argv)
    node = None
    server = None
    worker = None
    try:
        state = MonitorState()
        node = MonitorNode(state)
        # 未認証の初期監視UIをLANへ公開しない。外部公開はアクセス制御を決めてから。
        server = make_server("127.0.0.1", args.port, create_app(state), threaded=True)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        node.get_logger().info(f"Read-only monitor: http://127.0.0.1:{args.port}")
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if server is not None:
            if worker is not None and worker.is_alive():
                server.shutdown()
                worker.join()
            server.server_close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
