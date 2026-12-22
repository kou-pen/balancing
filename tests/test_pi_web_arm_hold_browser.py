#!/usr/bin/env python3
"""実機手動入力中のARM操作を、実ブラウザ(Firefox headless)と実際のmonitor.jsで検証する。

ROS・CAN・機体は使わない。HTTPは人工応答で、入力セッションだけ製品のManualInputTestを使う。
CTestには登録しない。Firefoxがない環境では終了コード77（未実施）を返す。
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "raspberry_pi/src/balancing_web"
sys.path.insert(0, str(WEB))
from balancing_web.manual_input_test import ManualInputTest  # noqa: E402

# 引数で別のmonitor.jsを渡すと、修正前の版で失敗することを確認できる。
SCRIPT = Path(sys.argv[1]) if len(sys.argv) > 1 else WEB / "balancing_web/static/monitor.js"

DRIVER = r"""
addEventListener("load", async ()=>{
  const wait = ms=>new Promise(r=>setTimeout(r,ms));
  const mark = name=>fetch("/mark",{method:"POST",body:JSON.stringify(name)});
  const hold = document.getElementById("input-hold");
  const op = n=>document.querySelector('[data-op="'+n+'"]');
  hold.setPointerCapture = ()=>{};  // 合成イベントには実ポインタがない
  const down = ()=>hold.dispatchEvent(new PointerEvent("pointerdown",{isPrimary:true,button:0,pointerId:1}));
  const up = ()=>hold.dispatchEvent(new PointerEvent("pointerup",{isPrimary:true,pointerId:1}));
  const ready = async()=>{ while (op(3).disabled || hold.disabled) await wait(50); };
  const armText = ()=>document.getElementById("arm-status")?.textContent ?? "";
  let answer = true, asked = 0, attempts = 0;
  window.confirm = ()=>{ ++asked; return answer; };
  try {
    await wait(3000);  // ブラウザ起動直後の負荷による遅延を試験対象から外す
    await ready(); await mark("declined");
    answer = false; op(3).click(); down(); await wait(1500); up(); answer = true;
    await ready(); await mark("held");
    // 応答が150msを超えると製品仕様で入力ごと取り消される。その表示が出た時だけやり直す。
    do {
      ++attempts; await ready();
      op(3).click(); window.dispatchEvent(new Event("blur")); await wait(300);
      down(); await wait(300); document.getElementById("input-forward").value = "0.5";
      await wait(1700); up();
    } while (attempts < 3 && armText().includes("通信遅延"));
    await mark("attempts "+attempts);
    await ready(); await mark("released");
    op(3).click(); down(); await wait(500); up(); await wait(200); down(); await wait(1500); up();
    await ready(); await mark("disarmed");
    op(3).click(); op(4).click(); await ready(); down(); await wait(1500); up();
    await ready(); await mark("expired");
    op(3).click(); await wait(10300); down(); await wait(1500); up();
    await mark(asked === 4+attempts ? "done" : "confirm count "+asked);
  } catch (error) { await mark("driver error: "+error); }
});
"""


def main():
    firefox = shutil.which("firefox")
    if firefox is None:
        print("SKIP: Firefoxなし。ブラウザ検証は未実施")
        return 77
    manual = ManualInputTest(require_neutral=True, nonzero_allowed=lambda: False)
    events, lock, finished = [], threading.Lock(), threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, body, kind="application/json", code=200):
            data = body.encode() if isinstance(body, str) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/":
                page = (WEB / "balancing_web/templates/index.html").read_text()
                page = re.sub(r"{%.*?%}", "", page)
                self.reply(page.replace("</head>", '<script src="/driver.js"></script></head>'), "text/html")
            elif self.path == "/driver.js":
                self.reply(DRIVER, "text/javascript")
            elif self.path == "/static/monitor.js":
                self.reply(SCRIPT.read_text(), "text/javascript")
            elif self.path == "/api/operation":
                self.reply({"enabled": True, "ready": True, "scope": "robot", "token": "t",
                            "allowed_operations": [1, 2, 3, 4, 5, 6, 7], "operations": []})
            elif self.path == "/api/input-test":
                self.reply({**manual.snapshot(), "scope": "physical", "token": "t",
                            "speed_mps": 1, "yaw_rad_s": 1, "age_ms": 100})
            else:
                self.reply({}, code=404)

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            now = time.monotonic()
            try:
                if self.path == "/mark":
                    if body.startswith("attempts "):
                        print("held", body)
                        return self.reply({})
                    with lock:
                        events.append(("mark", body, now))
                    if body not in ("declined", "held", "released", "disarmed", "expired"):
                        finished.set()
                elif self.path == "/api/operation/submit":
                    with lock:
                        events.append(("submit", body["operation"], now, manual.snapshot()["active"]))
                elif self.path == "/api/input-test/open":
                    return self.reply({"session": manual.open()})
                elif self.path == "/api/input-test/update":
                    manual.update(**body)
                    with lock:
                        events.append(("input", body["forward"], now))
                elif self.path == "/api/input-test/release":
                    manual.release(body["session"])
                self.reply({"accepted": True})
            except ValueError as exc:
                self.reply({"error": str(exc)}, code=409)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    # snap版Firefoxは隠しフォルダや/tmpを読めないため、作業ツリーのbuildを使う。
    (ROOT / "build").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / "build", ignore_cleanup_errors=True) as profile:
        browser = subprocess.Popen([firefox, "--headless", "--no-remote", "--profile", profile,
                                    f"http://127.0.0.1:{server.server_port}/"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            assert finished.wait(80), f"browser did not finish: {events[-3:]}"
        finally:
            browser.terminate()
            try:
                browser.wait(10)
            except subprocess.TimeoutExpired:
                browser.kill()
            server.shutdown()

    phases, current = {}, None
    for event in events:
        if event[0] == "mark":
            current = phases.setdefault(event[1], [])
        elif current is not None:
            current.append(event)
    assert "done" in phases, list(phases)
    submits = {name: [e for e in items if e[0] == "submit"] for name, items in phases.items()}
    # 確認後、押下を続けて中立が1秒以上受理されてから、入力が有効な間に一度だけARMする。
    assert [e[1] for e in submits["held"]] == [3], submits
    arm = submits["held"][0]
    inputs = [e for e in phases["held"] if e[0] == "input" and e[2] <= arm[2]]
    # 最後に途切れなく続いた区間だけを数える（150ms超の取消し後は新しい区間）。
    for i in range(len(inputs) - 1, 0, -1):
        if inputs[i][2] - inputs[i - 1][2] > .25:
            inputs = inputs[i:]
            break
    assert arm[3] and arm[2] - inputs[0][2] >= .95 and all(e[1] == 0 for e in inputs)
    # 確認の拒否・途中の解放・別操作・時間切れでは、その後に押し直してもARMしない。
    assert not submits["declined"] and not submits["released"] and not submits["expired"], submits
    assert [e[1] for e in submits["disarmed"]] == [4], submits
    print(f"PASS browser: ARM once while held after {arm[2]-inputs[0][2]:.2f}s neutral;"
          " declined/released/disarmed/expired do not arm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
