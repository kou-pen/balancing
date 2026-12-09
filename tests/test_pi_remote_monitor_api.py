#!/usr/bin/env python3
"""LAN直接接続と従来のローカル試験境界を確認。ネットワーク設定は変更しない。"""
from balancing_web.monitor import create_app
from balancing_web.state import MonitorState


class RecorderStub:
    def __init__(self):
        self.calls = []

    def snapshot(self):
        return {"phase": "idle", "available": {"/test": ["std_msgs/msg/String"]}}

    def start(self, mode, topics):
        self.calls.append((mode, topics))


def run():
    recorder = RecorderStub()
    client = create_app(MonitorState(), recorder, allow_lan=True).test_client()
    base = "http://192.168.1.50:8080"
    external = {"REMOTE_ADDR": "192.168.1.51"}
    token = client.get("/api/recording", base_url=base, environ_overrides=external).json["token"]
    body = {"mode": "selected", "topics": ["/test"]}
    headers = {"X-Recording-Token": token, "Origin": base}
    for path in ("/", "/api/state", "/api/recording", "/api/operation", "/api/input-test", "/static/monitor.js"):
        assert client.get(path, base_url=base, environ_overrides=external).status_code == 200
    assert client.get("/api/state", base_url="http://invalid.example", environ_overrides=external).status_code == 403
    assert client.get("/api/state", base_url="http://balancing.local:8080", environ_overrides=external).status_code == 200
    assert client.get("/api/state", base_url=base, headers={"Host": ".local:8080"}, environ_overrides=external).status_code == 403
    assert client.get("/api/state", base_url="http://evil.local.example:8080", environ_overrides=external).status_code == 403
    assert client.get("/api/recording", base_url="http://localhost", environ_overrides=external).status_code == 403
    assert client.get("/api/operation", base_url=base, environ_overrides=external).json["token"] is None
    assert client.get("/api/input-test", base_url=base, environ_overrides=external).json["token"] is None
    for h in ({"Origin": base}, {**headers, "Origin": "http://invalid.example"}):
        assert client.post("/api/recording/start", base_url=base, environ_overrides=external,
                           json=body, headers=h).status_code == 403
    assert recorder.calls == []
    assert client.post("/api/recording/start", base_url=base, environ_overrides=external,
                       json=body, headers=headers).status_code == 202
    assert recorder.calls == [("selected", ["/test"])]
    assert not client.get("/api/operation", base_url=base, environ_overrides=external).json["enabled"]
    assert not client.get("/api/input-test", base_url=base, environ_overrides=external).json["enabled"]
    assert client.post("/api/operation/submit", base_url=base, environ_overrides=external,
                       json={"operation":1,"source":0}, headers=headers).status_code == 403
    assert client.post("/api/input-test/open", base_url=base, environ_overrides=external,
                       json={}, headers=headers).status_code == 403
    local = create_app(MonitorState(), recorder).test_client()
    assert local.get("/api/state").status_code == 200
    assert local.get("/api/state", base_url=base, environ_overrides=external).status_code == 403
    assert local.get("/api/state", base_url="http://balancing.local:8080", environ_overrides=external).status_code == 403
    for kwargs in ({"operation": object()}, {"manual_input": object()}):
        try:
            create_app(MonitorState(), recorder, allow_lan=True, **kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError("LAN test controls allowed")
    print("PASS direct LAN HTTP / recording / cross-origin rejection / test controls remain local")


if __name__ == "__main__":
    run()
