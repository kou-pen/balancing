"""候補力学モデルとローカルWebの検証。実機認定ではない。"""
import json
import math
from pathlib import Path
import sys
import threading
import unittest
from http.server import HTTPServer
from urllib.request import urlopen, Request
from urllib.error import HTTPError
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from physical_candidate import geometry, derive, calculate
from simulation_web import Handler

class CandidateTests(unittest.TestCase):
    def test_geometry_closure(self):
        for L in (.2,.3,.4):
            p=geometry(L)["points"]
            for a,b,length in (("A","B",.12),("A","D",.12),("B","C",.12),
                               ("C","D",.12),("D","E",.1),("E","F",.1),
                               ("D","G",.1),("G","F",.1),("G","W",.22)):
                self.assertAlmostEqual(np.linalg.norm(p[a]-p[b]),length,places=10)
            self.assertAlmostEqual(np.linalg.norm(p["W"]),L)
    def test_cad_centers(self):
        # 復元した基準姿勢を丸めて再入力。元CADのXY重心6点との整合を確認。
        a,b=map(math.radians,[-52.114,-147.479])
        L=.440*math.cos((a-b)/2)
        centers=geometry(L,(a+b)/2+math.pi/2)["centers"]*1000+[-303.475,141.818]
        expected=[[-263.39,83.44],[-237.94,41.91],[-114.76,61.41],
                  [-334.53,122.02],[-367.81,29.95],[-223.88,-67.20]]
        self.assertLess(max(np.linalg.norm(centers-expected,axis=1)),.01)
    def test_mass_and_inertia(self):
        p,model,info=derive({})
        self.assertAlmostEqual(info["total_mass"],13.98535)
        # ブラウザ側へ渡す質点もLQR導出と同じ総質量を維持する。
        self.assertEqual(len(info["mass_terms"]),10)
        self.assertAlmostEqual(sum(row[0] for row in info["mass_terms"]),info["total_mass"])
        self.assertGreater(min(np.linalg.eigvalsh(info["mass_matrix"])),0)
        # 片脚総質量が同じなら、部品質量の変更は内訳の再配分。
        for changes in ({"leg1_mass":.2},{"wheel_mass":.56},
                        {"leg1_mass":.2,"wheel_mass":.56}):
            with self.subTest(changes=changes):
                _,changed,details=derive(changes)
                self.assertAlmostEqual(details["total_mass"],13.98535)
                self.assertAlmostEqual(details["unclassified_leg_mass_each"],
                    info["unclassified_leg_mass_each"]-sum(
                        changes[k]-v for k,v in (("leg1_mass",.1),("wheel_mass",.46))
                        if k in changes))
                self.assertNotEqual(changed["A"],model["A"])
        # 機体の実質量が増えた場合は片脚と全体の総量も明示的に更新する。
        _,_,heavier=derive({"leg1_mass":.2,"leg_assembly":2.11223,"cad_mass":10.53425})
        self.assertAlmostEqual(heavier["total_mass"],14.18535)
        self.assertAlmostEqual(heavier["unclassified_leg_mass_each"],info["unclassified_leg_mass_each"])
        with self.assertRaisesRegex(ValueError,"CAD質量"):
            derive({"wheel_mass":2.})
        self.assertAlmostEqual(derive({"hardware":1.})[2]["total_mass"],14.48535)
        self.assertAlmostEqual(derive({"fixed_fraction":0.})[2]["total_mass"],13.98535)
        self.assertFalse(model["physical_verified"])
        self.assertTrue(np.allclose(np.asarray(model["A"])[[0,2,4]][:,[1,3,5]],np.eye(3)))
    def test_recalculation(self):
        a=calculate({}); b=calculate({"body_height":.08,"length":.32})
        self.assertNotEqual(a["model"]["A"],b["model"]["A"])
        self.assertNotEqual(a["K_unverified_candidate"],b["K_unverified_candidate"])
        self.assertLess(a["pole_radius"],1)
        self.assertTrue(a["traces"]["open-loop"]["outside_linear_range"])
        self.assertFalse(a["traces"]["delayed"]["outside_linear_range"])
        self.assertLess(abs(a["traces"]["delayed"]["samples"][-1][1]),.01)
        self.assertNotIn("K_300",a)
    def test_invalid(self):
        for p in ({"length":.1},{"fixed_fraction":1.1},{"wheel_delay":1.5},
                  {"leg1_mass":0},{"body_inertia":0},{"unknown":1},{"radius":float("nan")}):
            with self.subTest(p=p),self.assertRaises(ValueError):
                derive(p)
    def test_spring_rotational_invariance(self):
        self.assertAlmostEqual(geometry(.3,0)["spring_length"],geometry(.3,.4)["spring_length"])
        self.assertAlmostEqual(derive({})[2]["spring_length"],.20680921814122552)
        self.assertGreater(derive({})[2]["spring_support"],0)

class WebTests(unittest.TestCase):
    def test_http(self):
        with HTTPServer(("127.0.0.1",0),Handler) as s:
            t=threading.Thread(target=s.serve_forever,daemon=True);t.start()
            try:
                url=f"http://127.0.0.1:{s.server_port}"
                with urlopen(url+"/",timeout=5) as r:
                    self.assertIn("/realtime",r.read().decode())
                with urlopen(url+"/realtime",timeout=5) as r:
                    self.assertIn("Realtime Lab",r.read().decode())
                with urlopen(url+"/realtime_balance.js",timeout=5) as r:
                    self.assertEqual(r.headers.get_content_type(),"text/javascript")
                    self.assertIn("class Simulation",r.read().decode())
                with urlopen(url+"/api/defaults",timeout=5) as r:
                    self.assertEqual(json.load(r)["length"],.3)
                def post(p):
                    return urlopen(Request(url+"/api/calculate",data=json.dumps(p).encode(),headers={"Content-Type":"application/json"}),timeout=5)
                with post({"hardware":.7}) as r:
                    self.assertAlmostEqual(json.load(r)["info"]["total_mass"],14.18535)
                with self.assertRaises(HTTPError) as err: post({"radius":0})
                self.assertEqual(err.exception.code,400)
                err.exception.close()
                with self.assertRaises(HTTPError) as err: urlopen(url+"/motor",timeout=5)
                self.assertEqual(err.exception.code,404)
                err.exception.close()
            finally:
                s.shutdown();t.join()

if __name__=="__main__":
    unittest.main()
