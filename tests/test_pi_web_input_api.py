#!/usr/bin/env python3
"""Flaskの実ルートと試験入力の結合。ROS executorも機体も起動しない。"""
from balancing_web.monitor import create_app
from balancing_web.manual_input_test import ManualInputTest
from balancing_web.state import MonitorState


def run():
    clock = [0.]
    state = MonitorState()
    test = ManualInputTest(lambda: clock[0])
    disabled = create_app(state, None).test_client()
    assert disabled.get("/api/input-test").json["token"] is None
    token = "invalid"
    assert not disabled.get("/api/input-test").json["enabled"]
    assert disabled.post("/api/input-test/open", json={}, headers={"X-Recording-Token":token}).status_code == 403
    client = create_app(state, None, manual_input=test).test_client()
    token = client.get("/api/input-test").json["token"]
    headers = {"X-Recording-Token":token}
    assert client.post("/api/input-test/open", json={}).status_code == 403
    assert client.post("/api/input-test/open", json={}, headers={**headers,"Origin":"https://invalid.example"}).status_code == 403
    assert client.post("/api/input-test/open", json={}, headers={**headers,"Host":"invalid.example"}).status_code == 403
    opened = client.post("/api/input-test/open", json={}, headers=headers)
    assert opened.status_code == 201
    key = opened.json["session"]
    assert client.post("/api/input-test/open", json={}, headers=headers).status_code == 409
    body = {"session":key,"sequence":1,"forward":.5,"turn":-.25}
    assert client.post("/api/input-test/update", json=body, headers=headers).status_code == 200
    assert client.get("/api/input-test").json["value"] == {"sequence":1,"forward":.5,"turn":-.25}
    assert client.post("/api/input-test/update", json=body, headers=headers).status_code == 409
    clock[0] = .25
    assert client.get("/api/input-test").json["value"] is None
    assert client.post("/api/input-test/update", json={**body,"sequence":2}, headers=headers).status_code == 409
    key = client.post("/api/input-test/open", json={}, headers=headers).json["session"]
    assert client.post("/api/input-test/release", json={"session":key}, headers=headers).status_code == 200
    assert not client.get("/api/input-test").json["active"]
    assert "手動入力テスト" in client.get("/").data.decode()
    assert "releaseInput" in client.get("/static/monitor.js").data.decode()
    print("PASS default disabled / HTTP restrictions / input ownership / expiry / release / assets")


if __name__ == "__main__":
    run()
