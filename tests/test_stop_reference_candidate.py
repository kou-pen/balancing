"""停止位置補正の数学比較と保持契約の回帰。"""
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from stop_reference_candidate import compare, reference_step, next_travel, stop_step_allowed

class StopReferenceCandidateTests(unittest.TestCase):
    def test_reference_transition_and_hold(self):
        ref=reference_step(.1,.15,0.,.25,1.,.02,.1)
        self.assertAlmostEqual(ref,.12)
        # ゼロ目標が継続する限り再捕捉しない。
        for _ in range(1000):
            ref=reference_step(ref,.17,0.,0.,1.,.02,0.)
        self.assertAlmostEqual(ref,.12)
        self.assertAlmostEqual(reference_step(-.1,-.15,0.,-.25,1.,.02,.1),-.12)
        self.assertAlmostEqual(reference_step(0.,.5,0.,0.,1.,.02,0.),.3)
        self.assertAlmostEqual(reference_step(.2,0.,.25,.25,1.,.02,.1),.2)

    def test_chatter_does_not_recapture(self):
        ref=.1; travel=0.; last=0.
        # 100回の微小パルスは通常の指令積分のみ、測定位置へ再捕捉しない。
        for speed in [.001,0.]*100:
            ref=reference_step(ref,.15,speed,last,1.,.02,travel)
            travel=next_travel(travel,speed,last);last=speed
        self.assertAlmostEqual(ref,.1002)
        self.assertEqual(travel,0.)
        self.assertAlmostEqual(next_travel(.1,-.001,.001),.000002)

    def test_stop_step_gate(self):
        self.assertTrue(stop_step_allowed([.2,.1]))
        self.assertFalse(stop_step_allowed([.200001,.1]))
        self.assertFalse(stop_step_allowed([.2,.100001]))

    def test_comparison(self):
        r=compare()
        self.assertFalse(r["physical_verified"])
        self.assertEqual(len(r["scenarios"]),8)
        self.assertEqual(len(r["candidates"]),8)
        self.assertIsNotNone(r["selected"])
        base=r["candidates"][0]["metrics"]
        s=r["candidates"][r["selected"]]
        self.assertTrue(s["accepted"])
        self.assertEqual(s["cap_m"],.02)
        self.assertLess(s["metrics"]["excursion"],.045)
        self.assertLess(s["metrics"]["net"],base["net"])
        self.assertLessEqual(s["metrics"]["jump"],.020001)
        self.assertLess(s["metrics"]["tracking"],1.)
        self.assertEqual(s["metrics"]["saturated"],0)
        self.assertTrue(all(stop_step_allowed(c["metrics"]["stop_request_step"]) for c in r["candidates"] if c["accepted"]))
        self.assertFalse(r["candidates"][4]["accepted"])
        self.assertGreater(r["candidates"][4]["metrics"]["jump"],.07)
        for row in r["push"][1]:
            self.assertLess(row["hold_reference_change_m"],1e-12)
            self.assertLess(row["hold_final_error_m"],.0001)

if __name__=="__main__":unittest.main()
