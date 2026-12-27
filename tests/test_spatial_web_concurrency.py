"""先行TCP接続や計算中でも静的リソースを返す回帰試験。"""
import json
import socket
import sys
import threading
import unittest
import urllib.request
import urllib.error
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from simulation_web import Handler,SimulationServer

class WebConcurrencyTests(unittest.TestCase):
    def test_idle_query_and_calculation(self):
        entered=threading.Event()
        release=threading.Event()
        def fake_simulate(*args,**kwargs):
            entered.set()
            if not release.wait(5):
                raise RuntimeError("test timeout")
            return {"physical_verified":False}
        with SimulationServer(("127.0.0.1",0),Handler) as server:
            thread=threading.Thread(target=server.serve_forever,daemon=True)
            thread.start()
            base=f"http://127.0.0.1:{server.server_port}"
            idle=socket.create_connection(server.server_address,timeout=2)
            def get(path):
                with urllib.request.urlopen(base+path,timeout=2) as f:
                    return f.status,f.read()
            def post():
                req=urllib.request.Request(base+"/api/spatial",data=b'{"scenario":"recover"}',
                    headers={"Content-Type":"application/json"})
                with urllib.request.urlopen(req,timeout=5) as f:
                    return json.load(f)
            try:
                self.assertEqual(get("/spatial?utm_source=chatgpt.com"),get("/spatial"))
                self.assertEqual(get("/spatial_balance_view.js")[0],200)
                with patch("simulation_web.simulate",side_effect=fake_simulate),ThreadPoolExecutor(1) as pool:
                    future=pool.submit(post)
                    try:
                        self.assertTrue(entered.wait(2))
                        self.assertEqual(get("/spatial")[0],200)
                        with self.assertRaises(urllib.error.HTTPError) as caught:
                            post()
                        self.assertEqual(caught.exception.code,503)
                    finally:
                        release.set()
                    self.assertFalse(future.result()["physical_verified"])
            finally:
                idle.close()
                release.set()
                server.shutdown()
                thread.join(timeout=2)

if __name__=="__main__":
    unittest.main()
