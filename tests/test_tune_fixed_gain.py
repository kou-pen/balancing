"""オフライン固定ゲイン探索の比較・未使用点回帰。製品設定は変更しない。"""
import unittest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from tune_fixed_gain import tune, motion_speed

class TuneFixedGainTests(unittest.TestCase):
    def test_motion_profile(self):
        for t,v in [(0,0),(1,0),(1.5,.125),(2,.25),(4,.25),(4.5,.125),(5,0),(8,0),(9,-.25),(11,-.25),(12,0)]:
            self.assertAlmostEqual(motion_speed(t,2),v)
        self.assertAlmostEqual(motion_speed(7,5),.25)
        self.assertAlmostEqual(motion_speed(17,5),-.25)

    def test_candidate(self):
        r=tune()
        self.assertFalse(r["physical_verified"])
        self.assertEqual(len(r["candidates"]),48)
        base=r["candidates"][0]
        self.assertEqual(base["stability"]["stable"],399)
        self.assertAlmostEqual(base["metrics"]["tracking"],16.00068,places=3)
        self.assertIsNotNone(r["selected"])
        selected=r["candidates"][r["selected"]]
        self.assertTrue(selected["accepted"])
        self.assertEqual(selected["stability"]["stable"],405)
        self.assertLess(selected["metrics"]["tracking"],1)
        self.assertLess(selected["metrics"]["drift"],.06)
        self.assertLess(selected["stability"]["worst"],base["stability"]["worst"])
        self.assertEqual(selected["metrics"]["saturated"],0)
        self.assertEqual(r["validation"]["selected"]["cases"],96)
        self.assertEqual(r["validation"]["selected"]["stable"],96)
        for group in ("robustness","holdout"):
            cases=r["worst_motion"][group]
            self.assertEqual(len(cases),5)
            self.assertTrue(all(not c["motion"]["outside"] for c in cases))
            self.assertEqual(cases[0]["radius"],max(c["radius"] for c in cases))
        self.assertTrue(all(m["tracking_error_pct"]<1 and not m["outside"] and m["saturation_ticks"]==0
                            for m in r["long_motion"][1]))

if __name__=="__main__":unittest.main()
