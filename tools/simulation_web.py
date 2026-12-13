"""設計Web（既定はループバック、明示指定でプライベートIPv4）。実機CAN/ROS/FWへの接続なし。"""
import argparse
import json
import ipaddress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import BoundedSemaphore
from urllib.parse import urlsplit
from pathlib import Path
from physical_candidate import DEFAULTS, calculate
from gain_schedule import DEFAULT_SCHEDULE, calculate_schedule
from spatial_balance import simulate, SCENARIOS
from spatial_live import LIVE

PAGE=Path(__file__).with_name("simulation_web.html")
# 計算は同時1件に制限するが、静的ファイルの応答を塞がない。
CALCULATION=BoundedSemaphore(1)

class SimulationServer(ThreadingHTTPServer):
    def get_request(self):
        sock, address = super().get_request()
        # ブラウザの先行接続や未完了リクエストを無期限に保持しない。
        sock.settimeout(10)
        return sock, address
class Handler(BaseHTTPRequestHandler):
    def send(self,code,body,kind):
        self.send_response(code)
        self.send_header("Content-Type",kind)
        self.send_header("Content-Length",str(len(body)))
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.end_headers()
        self.wfile.write(body)
    def json(self,code,body):
        self.send(code,json.dumps(body,allow_nan=False).encode(),"application/json; charset=utf-8")
    def do_GET(self):
        path=urlsplit(self.path).path
        if path=="/": self.send(200,PAGE.read_bytes(),"text/html; charset=utf-8")
        elif path=="/realtime": self.send(200,PAGE.with_name("realtime_balance.html").read_bytes(),"text/html; charset=utf-8")
        elif path=="/realtime_balance.js": self.send(200,PAGE.with_name("realtime_balance.js").read_bytes(),"text/javascript; charset=utf-8")
        elif path=="/spatial": self.send(200,PAGE.with_name("spatial_live.html").read_bytes(),"text/html; charset=utf-8")
        elif path=="/spatial/replay": self.send(200,PAGE.with_name("spatial_balance.html").read_bytes(),"text/html; charset=utf-8")
        elif path=="/spatial_live_view.js": self.send(200,PAGE.with_name("spatial_live_view.js").read_bytes(),"text/javascript; charset=utf-8")
        elif path=="/spatial_balance_view.js": self.send(200,PAGE.with_name("spatial_balance_view.js").read_bytes(),"text/javascript; charset=utf-8")
        elif path=="/api/defaults": self.json(200,DEFAULTS)
        elif path=="/api/schedule-defaults": self.json(200,DEFAULT_SCHEDULE)
        else: self.json(404,{"error":"not found"})
    def do_POST(self):
        path=urlsplit(self.path).path
        if path not in ("/api/calculate","/api/schedule","/api/spatial","/api/live/start","/api/live/input"):
            self.json(404,{"error":"not found"}); return
        # 外部ページからのフォーム送信や大きな入力を受けない。CORSは許可しない。
        if self.headers.get("Content-Type","").split(";")[0]!="application/json":
            self.json(415,{"error":"JSON only"}); return
        try:
            n=int(self.headers.get("Content-Length","0"))
            if not 0<n<=16384: raise ValueError("入力サイズ範囲外")
            data=json.loads(self.rfile.read(n))
            if path.startswith("/api/live/"):
                self.json(200,LIVE.start(data) if path.endswith("/start") else LIVE.update(data));return
            if not CALCULATION.acquire(blocking=False):
                self.json(503,{"error":"別の計算が実行中です。完了後に再試行してください。"}); return
            try:
                result=self.calculate_request(path,data)
            finally:
                CALCULATION.release()
            self.json(200,result)
        except (ValueError,ArithmeticError,RuntimeError,TypeError,OSError) as exc:
            self.json(400,{"error":str(exc)})

    def calculate_request(self,path,data):
        if path=="/api/spatial":
            if not isinstance(data,dict) or set(data)-{"scenario","duration","speed_mps"} or "scenario" not in data or not isinstance(data["scenario"],str) or data["scenario"] not in SCENARIOS:
                raise ValueError("指定シナリオのみ")
            duration=data.get("duration",4.)
            speed=data.get("speed_mps",.18)
            if type(duration) not in (int,float) or type(speed) not in (int,float) or not 4<=duration<=8:
                raise ValueError("時間4〜8s、速度0〜0.5m/s")
            result=simulate(data["scenario"],duration=duration,speed_mps=speed)
        elif path=="/api/schedule":
            if not isinstance(data,dict) or set(data)!={"parameters","schedule"}:
                raise ValueError("parameters と schedule が必要")
            result=calculate_schedule(data["parameters"],data["schedule"])
        else:
            result=calculate(data)
        return result

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port",type=int,default=8768)
    parser.add_argument("--host",default="127.0.0.1",help="待受IPv4アドレス（ループバックまたはプライベートIPを明示）")
    args=parser.parse_args()
    try:
        address=ipaddress.IPv4Address(args.host)
    except ValueError:
        parser.error("--host は具体的なIPv4アドレスを指定")
    # 外部公開を避け、VMの使用するインターフェースだけを明示的に選択する。
    private=any(address in ipaddress.IPv4Network(net) for net in ("10.0.0.0/8","172.16.0.0/12","192.168.0.0/16"))
    if not (address.is_loopback or private):
        parser.error("--host はループバックまたはRFC1918プライベートIPv4のみ")
    with SimulationServer((str(address),args.port),Handler) as server:
        print(f"http://{address}:{args.port}",flush=True)
        server.serve_forever()

if __name__=="__main__":
    main()
