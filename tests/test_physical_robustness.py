"""固定の設計ゲインを異なるプラントへ適用する感度評価の回帰。"""
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from physical_robustness import robustness

class RobustnessTests(unittest.TestCase):
    def test_nominal_schedule_under_parameter_variations(self):
        r=robustness()
        self.assertFalse(r["physical_verified"])
        self.assertEqual(r["method"],"linear_delta")
        self.assertEqual(r["cases"],405)
        self.assertEqual(r["stable_cases"],405)
        self.assertLess(r["worst"]["radius"],1)
        self.assertEqual(len(r["time_response_cases"]),9)
        self.assertTrue(all(not t["outside_linear_range"] for t in r["time_response_cases"]))
        self.assertGreater(abs(r["worst"]["eq_error_deg"]),.1)
        self.assertEqual(len(r["spring_support_cases"]),9)
        for L in (200,300,400):
            a=[x["support_n"] for x in r["spring_support_cases"] if x["length_mm"]==L]
            self.assertAlmostEqual(a[0],.8*a[1],places=9)
            self.assertAlmostEqual(a[2],1.2*a[1],places=9)

if __name__=="__main__": unittest.main()
