"""停止位置補正の数学比較と保持契約の回帰。"""
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from stop_reference_candidate import compare, reference_step

class StopReferenceCandidateTests(unittest.TestCase):
    def test_reference_transition_and_hold(self):
        ref=reference_step(.1,.15,0.,.25,1.,.02)
        self.assertAlmostEqual(ref,.12)
        # ゼロ目標が継続する限り再捕捉しない。
        for _ in range(1000):
            ref=reference_step(ref,.17,0.,0.,1.,.02)
        self.assertAlmostEqual(ref,.12)
        self.assertAlmostEqual(reference_step(-.1,-.15,0.,-.25,1.,.02),-.12)
        self.assertAlmostEqual(reference_step(0.,.5,0.,0.,1.,.02),.3)
        self.assertAlmostEqual(reference_step(.2,0.,.25,.25,1.,.02),.2)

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
        self.assertFalse(r["candidates"][4]["accepted"])
        self.assertGreater(r["candidates"][4]["metrics"]["jump"],.07)
        for row in r["push"][1]:
            self.assertLess(row["hold_reference_change_m"],1e-12)
            self.assertLess(row["hold_final_error_m"],.0001)

if __name__=="__main__":unittest.main()
