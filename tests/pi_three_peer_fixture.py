"""実F303/F446のホストSILを隔離vcan試験へ接続する。製品モジュールではない。"""
import os
import select
import socket
import struct
import subprocess
import time
from pathlib import Path

# 受信するのはPiの既存操作・速度フレームのみ。基板出力は再入力しない。
PI_IDS = frozenset((
    0x0840C801, 0x0440C802, 0x0880C402, 0x0480C403,
    0x0880C404, 0x0880C405, 0x0004FC01, 0x0880C401,
))


def build_fixture():
    from test_pi_vcan_integration import preflight
    preflight()
    root = Path(__file__).resolve().parents[1]
    build = root / "build/pi-three-peer-sil"
    # 毎回現在のソースをビルドする。古いバイナリや任意の実行パスを受け付けない。
    subprocess.run(["cmake", "-S", str(root), "-B", str(build),
                    "-DCMAKE_BUILD_TYPE=Debug"], check=True, timeout=45)
    subprocess.run(["cmake", "--build", str(build), "--target",
                    "balancing_f446_can1_runtime_tests", "-j", "6"],
                   check=True, timeout=80)
    return build / "balancing_f446_can1_runtime_tests"


class Boards:
    """子プロセスにはCANデバイスを渡さず、1ステップずつ仮想時間を進める。"""
    def __init__(self, executable, directory, bus):
        from test_pi_vcan_integration import preflight
        preflight()
        self.bus = bus
        self.log = (directory / "boards.log").open("w+")
        self.process = subprocess.Popen([str(executable), "--drive-sil-vcan-bridge"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, bufsize=0)
        self.buffer = b""
        self.state = None
        self.states = []
        self.sent = []
        self.started = False

    def line(self):
        deadline = time.monotonic() + 2
        while b"\n" not in self.buffer:
            remaining = deadline - time.monotonic()
            assert remaining > 0, "board step timeout"
            ready, _, _ = select.select([self.process.stdout], [], [], remaining)
            assert ready, "board step timeout"
            block = os.read(self.process.stdout.fileno(), 4096)
            assert block, "board process ended"
            self.buffer += block
            assert len(self.buffer) < 65536, "invalid board output"
        line, self.buffer = self.buffer.split(b"\n", 1)
        return line.decode("ascii").split()

    def step(self, frame=None):
        assert self.process.poll() is None
        if frame is None:
            # 起動最初の明示POWER_OFFを受けるまで電池接続fixtureを進めない。
            if not self.started:
                return
            command = "T"
        else:
            ident, data = frame
            assert ident & socket.CAN_EFF_FLAG
            ident &= socket.CAN_EFF_MASK
            assert ident in PI_IDS and len(data) <= 8
            if not self.started:
                assert ident == 0x0440C802
                self.started = True
            command = f"R {ident:x} {len(data)} " + " ".join(f"{x:02x}" for x in data)
        self.process.stdin.write((command + "\n").encode("ascii"))
        # 実Applicationが生成した拡張フレームをそのままカーネルvcanに配送。
        # Sは独立した模擬モータ/論理出力観測。Piの状態報告に変換しない。
        for _ in range(64):
            line = self.line()
            if line[0] == "F":
                ident, dlc = int(line[1], 16), int(line[2])
                data = bytes(int(x, 16) for x in line[3:])
                assert 0 <= ident <= socket.CAN_EFF_MASK and len(data) == dlc <= 8
                assert ident not in PI_IDS, "unexpected Pi request from boards"
                packet = struct.pack("=IB3x8s", ident | socket.CAN_EFF_FLAG,
                                     dlc, data.ljust(8, b"\0"))
                assert self.bus.send(packet) == 16
                self.sent.append((ident, data))
                continue
            assert line[0] == "S" and len(line) == 14, line
            keys = ("time", "power", "robot", "pre", "main", "ready",
                    "stop", "enable", "torque", "zero", "current")
            state = dict(zip(keys, map(int, line[1:12])))
            state.update(speed=float(line[12]), yaw=float(line[13]))
            assert state["time"] == (self.state["time"] if self.state else 0) + 2000
            self.state = state
            self.states.append(state)
            return
        raise AssertionError("too many board outputs in one cycle")

    def close(self):
        try:
            self.process.stdin.close()
            assert self.process.wait(timeout=3) == 0, "board exit failed"
        finally:
            if self.process.poll() is None:
                self.process.kill()
                self.process.wait(timeout=3)
            self.process.stdout.close()
            self.log.seek(0)
            print(self.log.read()[-4000:])
            self.log.close()


def scenario(boards, get, post, until, drain, frames, operations, candidates,
             Operate, OperationResult):
    """HTTP要求だけを用いて起動/駆動/停止を検証。人工CAN応答を注入しない。"""
    q = Operate.Request
    def row(key):
        return next((r for r in get("/api/operation")["operations"] if r["id"] == key), {})
    def submit(op, source=0):
        return post("/api/operation/submit", {"operation":op,"source":source}, 202)["id"]
    def operation(op, ident, source=0, expected=OperationResult.ACCEPTED, tracked=True):
        before, observed = len(frames), len(operations)
        key = submit(op, source)
        phase = "completed" if tracked else "untracked"
        r = until(lambda: r if (r:=row(key)).get("phase")==phase else None,
                  f"real board result op={op}", 4)
        if tracked:
            assert r["completion"]==OperationResult.MATCHED and r["wire_result"]==expected, r
        payload = struct.pack(">H", r["request_id"]) if tracked else b""
        if op == q.SELECT_SOURCE:
            payload += bytes([source])
        until(lambda: len(frames)>before and len(operations)>observed, "actual Pi operation")
        assert frames[before:] == [(ident | socket.CAN_EFF_FLAG,payload)]
        assert len(operations)==observed+1
    def state(power, robot, source=1):
        def ready():
            s = get("/api/state")
            return (s["power"]["quality"]==s["robot"]["quality"]=="fresh" and
                    s["power"]["values"]["state"]==power and
                    s["robot"]["values"]["state"]==robot and
                    s["robot"]["values"]["source"]==source and
                    boards.state["power"]==power and boards.state["robot"]==robot)
        until(ready, f"real board state {power}/{robot}/{source}", 6)
    def reject(op):
        before = len(frames)
        key=submit(op)
        until(lambda: row(key).get("phase")=="rejected", "local rejection")
        drain(.03)
        assert len(frames)==before

    reject(q.ARM)
    operation(q.POWER_OFF,0x0440C802,expected=OperationResult.ALREADY_IN_STATE)
    state(0,0,0)
    operation(q.POWER_ON,0x0840C801)
    state(2,0,0)
    assert boards.state["main"] and not boards.state["pre"]
    assert any(s["pre"] and not s["main"] for s in boards.states)
    assert any(s["pre"] and s["main"] for s in boards.states)
    reject(q.ARM)
    operation(q.SELECT_SOURCE,0x0880C405,source=1)
    state(2,0)
    print("PASS real F303 precharge/BUS READY and F446 source via HTTP/vcan",flush=True)

    session=None
    sequence=0
    def move(forward=0.0,turn=0.0):
        nonlocal session, sequence
        # HTTPセッションは実時間250msで失効する。状態報告待ちをまたいだ
        # 場合は新規セッションを開き、失効前の入力を再送しない。
        if not get("/api/input-test")["active"]:
            session=post("/api/input-test/open",{},201)["session"]
            sequence=0
        sequence+=1
        before, observed=len(frames),len(candidates)
        post("/api/input-test/update",{"session":session,"sequence":sequence,
                                      "forward":forward,"turn":turn})
        until(lambda: len(frames)>before and len(candidates)>observed,"real HTTP motion")
        assert frames[before:]==[(0x0880C401|socket.CAN_EFF_FLAG,
                                  struct.pack(">ff",forward,turn*2))]
        assert len(candidates)==observed+1
    def neutral():
        move();move()
        until(lambda: boards.state["ready"],"F446 neutral confirmation")
    neutral()
    operation(q.ARM,0x0880C402)
    state(2,2)
    neutral()
    start=len(boards.states)
    move(.5,-.25)
    until(lambda: boards.state["speed"]>0 and boards.state["yaw"]<0 and
          any(s["current"] for s in boards.states[start:]) and
          any(s["torque"] for s in boards.states[start:]),"nonzero simulated drive")
    print("PASS real Web motion -> LQR/VMC -> mock RS06/C620 output",flush=True)

    start=len(boards.states)
    operation(q.DISARM,0x0480C403)
    state(2,0)
    assert sum(s["stop"] for s in boards.states[start:])>=4
    assert boards.state["zero"] and not boards.state["current"]
    neutral()
    operation(q.ARM,0x0880C402)
    state(2,2)
    operation(q.POWER_OFF,0x0440C802)
    state(0,3)
    assert not boards.state["main"] and not boards.state["pre"]
    reject(q.ARM)
    operation(q.POWER_ON,0x0840C801)
    state(2,3)
    operation(q.CLEAR_FAULT,0x0880C404)
    state(2,0)
    assert not boards.state["current"] and not boards.state["torque"]
    neutral()
    operation(q.ARM,0x0880C402)
    state(2,2)
    operation(q.EMERGENCY_STOP,0x0004FC01,tracked=False)
    state(3,3)
    assert not boards.state["main"] and not boards.state["pre"]
    assert not boards.state["current"] and not boards.state["torque"]
    if get("/api/input-test")["active"]:
        post("/api/input-test/release",{"session":session})
    print("PASS real boards DISARM / power loss / explicit CLEAR_FAULT / separate ARM / ESTOP",flush=True)
