"""ローカル専用設計Web。実機CAN/ROS/FWへの接続なし。"""
import argparse
import json
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from physical_candidate import DEFAULTS, calculate

PAGE=Path(__file__).with_name("simulation_web.html")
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
        if self.path=="/": self.send(200,PAGE.read_bytes(),"text/html; charset=utf-8")
        elif self.path=="/api/defaults": self.json(200,DEFAULTS)
        else: self.json(404,{"error":"not found"})
    def do_POST(self):
        if self.path!="/api/calculate":
            self.json(404,{"error":"not found"}); return
        # 外部ページからのフォーム送信や大きな入力を受けない。CORSは許可しない。
        if self.headers.get("Content-Type","").split(";")[0]!="application/json":
            self.json(415,{"error":"JSON only"}); return
        try:
            n=int(self.headers.get("Content-Length","0"))
            if not 0<n<=16384: raise ValueError("入力サイズ範囲外")
            data=json.loads(self.rfile.read(n))
            result=calculate(data)
            self.json(200,result)
        except (ValueError,ArithmeticError,RuntimeError,TypeError) as exc:
            self.json(400,{"error":str(exc)})

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port",type=int,default=8768)
    args=parser.parse_args()
    with HTTPServer(("127.0.0.1",args.port),Handler) as server:
        print(f"http://127.0.0.1:{args.port}",flush=True)
        server.serve_forever()

if __name__=="__main__":
    main()
