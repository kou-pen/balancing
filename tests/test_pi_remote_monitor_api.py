#!/usr/bin/env python3
"""外部監視用SSH転送のHTTP境界を検査。SSH設定・鍵・ネットワークは変更しない。"""
from balancing_web.monitor import create_app
from balancing_web.state import MonitorState


class RecorderStub:
    """記録受付が境界検査を通過した時だけ呼ばれることを確認する。"""

    def __init__(self):
        self.calls = []

    def snapshot(self):
        return {"phase": "idle", "available": {"/test": ["std_msgs/msg/String"]}}

    def start(self, mode, topics):
        self.calls.append((mode, topics))


def run():
    recorder = RecorderStub()
    client = create_app(MonitorState(), recorder).test_client()
    # SSHローカル転送ではブラウザ側のHostポートがPi側とは異なり得る。
    base = "http://127.0.0.1:18080"
    local = {"REMOTE_ADDR": "127.0.0.1"}
    external = {"REMOTE_ADDR": "192.0.2.10"}
    token = client.get("/api/recording", base_url=base, environ_overrides=local).json["token"]
    body = {"mode": "selected", "topics": ["/test"]}
    headers = {"X-Recording-Token": token, "Origin": base}
    for path in ("/", "/api/state", "/api/recording", "/api/operation", "/api/input-test", "/static/monitor.js"):
        assert client.get(path, base_url=base, environ_overrides=local).status_code == 200
        assert client.get(path, base_url=base, environ_overrides=external).status_code == 403
        assert client.get(path, base_url=base, environ_overrides=external,
                          headers={"X-Forwarded-For": "127.0.0.1", "Forwarded": "for=127.0.0.1"}).status_code == 403
    assert client.get("/api/state", base_url="http://invalid.example", environ_overrides=local).status_code == 403
    for address, request_headers in (
        (external, headers),
        (external, {**headers, "X-Forwarded-For": "127.0.0.1"}),
        (local, {**headers, "Origin": "http://invalid.example"}),
        (local, {"Origin": base}),
    ):
        assert client.post("/api/recording/start", base_url=base, environ_overrides=address,
                           json=body, headers=request_headers).status_code == 403
    assert recorder.calls == []
    assert client.post("/api/recording/start", base_url=base, environ_overrides=local,
                       json=body, headers=headers).status_code == 202
    assert recorder.calls == [("selected", ["/test"])]
    # 監視Launch相当では、正しいローカルtokenを持っていても試験操作を許可しない。
    assert not client.get("/api/operation", base_url=base).json["enabled"]
    assert not client.get("/api/input-test", base_url=base).json["enabled"]
    assert client.post("/api/operation/submit", base_url=base, json={"operation":1,"source":0},
                       headers=headers).status_code == 403
    assert client.post("/api/input-test/open", base_url=base, json={}, headers=headers).status_code == 403
    print("PASS loopback HTTP / alternate local port / remote and proxy-header rejection / recording / operation disabled")


if __name__ == "__main__":
    run()
