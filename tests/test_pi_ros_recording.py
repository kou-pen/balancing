#!/usr/bin/env python3
"""独立Zenohと一時ディレクトリで実MCAP記録・終了・読出しを確認する。"""
import json
import os
import socket
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
import rosbag2_py
from std_msgs.msg import String
from rclpy.serialization import deserialize_message
from ament_index_python.packages import get_package_prefix
from test_pi_ros_receive import loopback_configs, stop


def run(directory):
    port = loopback_configs(directory)
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        http_port = s.getsockname()[1]
    url = f"http://127.0.0.1:{http_port}"
    processes, logs = [], []
    node = None

    def start(package, executable, args):
        log = (directory / (executable + ".log")).open("w+")
        logs.append(log)
        p = subprocess.Popen([str(Path(get_package_prefix(package)) / "lib" / package / executable),
                              *args], stdout=log, stderr=subprocess.STDOUT)
        processes.append(p)
        return p

    def until(fn, label, timeout=10):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            assert all(p.poll() is None for p in processes), label + ": process exited"
            try:
                result = fn()
                if result:
                    return result
            except OSError:
                pass
            time.sleep(.05)
        raise AssertionError(label)

    def get():
        with urllib.request.urlopen(url + "/api/recording", timeout=2) as response:
            return json.load(response)

    def post(action, body, token=None, origin=None, expected=202):
        headers = {"Content-Type": "application/json"}
        if token is not None:
            headers["X-Recording-Token"] = token
        if origin is not None:
            headers["Origin"] = origin
        req = urllib.request.Request(url + "/api/recording/" + action,
                                     data=json.dumps(body).encode(), headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=2) as response:
                assert response.status == expected
        except urllib.error.HTTPError as e:
            assert e.code == expected, (e.code, e.read())

    def read_bag(path):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        data = {}
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            if topic.startswith(ns + "/"):
                data.setdefault(topic, []).append(deserialize_message(raw, String).data)
        return data

    try:
        start("rmw_zenoh_cpp", "rmw_zenohd", [])
        def router_ready():
            with socket.create_connection(("127.0.0.1", port), timeout=.1):
                return True
        until(router_ready, "router")
        ns = f"/bag_test_{os.getpid()}"
        start("balancing_web", "monitor", ["--port", str(http_port), "--bag-dir", str(directory / "bags"),
                                          "--ros-args", "-r", f"__ns:={ns}"])
        until(lambda: get()["graph_fresh"], "HTTP and graph")
        rclpy.init()
        node = rclpy.create_node("bag_test", namespace=ns)
        a = node.create_publisher(String, "a", 10)
        b = node.create_publisher(String, "b", 10)
        an, bn = ns + "/a", ns + "/b"
        status = until(lambda: (s if an in (s := get())["available"] and bn in s["available"] else None), "topics")
        token = status["token"]
        post("start", {"mode":"selected","topics":[an]}, expected=403)
        post("start", {"mode":"selected","topics":[an]}, token, "https://invalid.example", 403)
        post("start", {"mode":"selected","topics":["--output"]}, token, expected=409)
        post("start", {"mode":"selected","topics":[an],"path":"/tmp/invalid"}, token, expected=400)
        print("PASS graph discovery and restricted HTTP inputs", flush=True)

        def record(mode, topics):
            post("start", {"mode":mode,"topics":topics}, token)
            running = until(lambda: (s if (s := get())["phase"] == "running" else None), "recorder active")
            post("start", {"mode":mode,"topics":topics}, token, expected=409)
            until(lambda: a.get_subscription_count() > 0 and
                  (mode == "selected" or b.get_subscription_count() > 0), "recorder discovery")
            for i in range(30):
                a.publish(String(data=f"a-{i}"))
                b.publish(String(data=f"b-{i}"))
                time.sleep(.02)
            post("stop", {}, token)
            final = until(lambda: (s if (s := get())["phase"] in ("finished","error") else None), "stop")
            assert final["phase"] == "finished", final
            assert final["path"] == running["path"]
            path = Path(final["path"])
            assert path.parent == directory / "bags" and (path / "metadata.yaml").is_file()
            assert list(path.glob("*.mcap"))
            return path, read_bag(path)

        path1, selected = record("selected", [an])
        assert an in selected and bn not in selected and "a-29" in selected[an], selected
        print("PASS selected MCAP actual payload / stop / metadata", flush=True)
        until(lambda: not a.get_subscription_count(), "previous recorder departed")
        path2, all_topics = record("all", [])
        assert path1 != path2 and an in all_topics and bn in all_topics, all_topics
        assert "a-29" in all_topics[an] and "b-29" in all_topics[bn], all_topics
        assert path1.exists()
        print("PASS all public topics MCAP actual payload / distinct directories / no deletion", flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for p in reversed(processes):
            stop(p)
        for log in logs:
            log.seek(0)
            print(log.read()[-2000:])
            log.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-bag-test-") as directory:
        run(Path(directory))
    print("ROS bag recording integration PASS")
