"""脚長別候補ゲインの独立点検とWeb API回帰。実機認定ではない。"""
import json
from pathlib import Path
import sys
import threading
import unittest
from http.server import HTTPServer
from urllib.request import urlopen, Request
from urllib.error import HTTPError
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from gain_schedule import calculate_schedule, evaluate, lifted_radius, schedule_options, preserves_margin
from simulation_web import Handler

class ScheduleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report=calculate_schedule({})

    def test_default_comparison(self):
        r=self.report
        self.assertFalse(r["physical_verified"])
        self.assertEqual(len(r["train_lengths_mm"]),41)
        self.assertEqual(len(r["validation_lengths_mm"]),161)
        self.assertEqual(len(r["column_order"]),13)
        self.assertEqual(r["recommended"],"linear_delta")
        self.assertLess(r["reference_delayed_radius"],1)
        self.assertEqual(r["spring_out_of_range_mm"],[])
        c={v["name"]:v for v in r["candidates"]}
        self.assertFalse(c["poly2"]["accepted"])
        self.assertTrue(c["poly4"]["accepted"])
        self.assertTrue(c["linear_delta"]["accepted"])
        self.assertLess(c["linear_delta"]["max_gain_error_pct"],.012)
        self.assertLess(c["linear_delta"]["max_delayed_radius"],1)

    def test_endpoint_and_float32(self):
        # 端点で最終区間を選び、範囲外を外挿しない。評価値の型も確認。
        for c in self.report["candidates"]:
            with self.subTest(candidate=c["name"]):
                a=evaluate(c,200); b=evaluate(c,400)
                self.assertEqual(a.dtype,np.float32)
                np.testing.assert_array_equal(a,evaluate(c,100))
                np.testing.assert_array_equal(b,evaluate(c,500))
                np.testing.assert_array_equal(a,np.array(c["values"][0],dtype=np.float32))
                np.testing.assert_array_equal(b,np.array(c["values"][-1],dtype=np.float32))

    def test_lifted_radius(self):
        # 遅延・保持が作用しないゼロ入力写像では、2 tick極を1 tickへ戻すと既知値。
        a=np.eye(6)*.9; b=np.zeros((6,2)); k=np.zeros((2,6))
        self.assertAlmostEqual(lifted_radius(a,b,k,(0,0)),.9)
        self.assertAlmostEqual(lifted_radius(a,b,k,(2,3)),.9)
        # 車輪単軸を独立に取り出すと1 tick遅延系の特性方程式が既知。
        b[0,0]=1; k[0,0]=.5
        expected=max(abs(np.roots([1,-.9,.5])))
        a[1:,1:]=np.eye(5)*.1
        self.assertAlmostEqual(lifted_radius(a,b,k,(1,0)),expected)

    def test_pointwise_margin(self):
        # 全域の最大値だけなら通るが、200mmで余裕の70%を失う。
        self.assertFalse(preserves_margin([.997,.99764],[.990,.99764]))
        self.assertTrue(preserves_margin([.9909,.99764],[.990,.99764]))

    def test_no_candidate_and_invalid(self):
        self.assertIsNone(calculate_schedule({},{"gain_error_pct":1e-9})["recommended"])
        for p in ({"step_mm":0},{"step_mm":7},{"min_mm":180},{"max_mm":200},
                  {"gain_error_pct":0},{"step_mm":1.5},{"unknown":1}):
            with self.subTest(p=p),self.assertRaises(ValueError):schedule_options(p)
        with self.assertRaises(ValueError):calculate_schedule({"wheel_delay":21})

    def test_parameter_recalculation(self):
        r=calculate_schedule({"hardware":1.},{"min_mm":280,"max_mm":320,"step_mm":10})
        self.assertEqual(len(r["train_lengths_mm"]),5)
        self.assertEqual(r["parameters"]["hardware"],1.)
        base=calculate_schedule({},{"min_mm":280,"max_mm":320,"step_mm":10})
        self.assertNotEqual(r["reference_values"],base["reference_values"])

class ScheduleWebTests(unittest.TestCase):
    def test_http(self):
        with HTTPServer(("127.0.0.1",0),Handler) as server:
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            try:
                url=f"http://127.0.0.1:{server.server_port}"
                with urlopen(url+"/",timeout=5) as res:
                    self.assertIn("ゲインスケジュール",res.read().decode())
                with urlopen(url+"/api/schedule-defaults",timeout=5) as res:
                    self.assertEqual(json.load(res)["step_mm"],5)
                def post(data):
                    return urlopen(Request(url+"/api/schedule",data=json.dumps(data).encode(),headers={"Content-Type":"application/json"}),timeout=10)
                with post({"parameters":{},"schedule":{"min_mm":280,"max_mm":320,"step_mm":10}}) as res:
                    self.assertFalse(json.load(res)["physical_verified"])
                for data in ({},{"parameters":{},"schedule":{"step_mm":0}},
                             {"parameters":{"wheel_delay":20,"hip_delay":20},"schedule":{"step_mm":1}},
                             {"parameters":{"wheel_delay":20,"hip_delay":20},"schedule":{"step_mm":5}}):
                    with self.assertRaises(HTTPError) as err:post(data)
                    self.assertEqual(err.exception.code,400);err.exception.close()
            finally:
                server.shutdown();thread.join()

if __name__=="__main__":
    unittest.main()
