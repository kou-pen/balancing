"""固定K_300の感度試験。既知の不安定条件を合格扱いしない。"""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from fixed_gain_sensitivity import fixed_gain_report
from physical_candidate import derive
from linear_sim import design_lqr, parse_lqr_case

class FixedGainSensitivityTests(unittest.TestCase):
    def test_fixed_gain(self):
        r=fixed_gain_report()
        _,model,_=derive({})
        case=parse_lqr_case(model,allow_physical_candidate=True)
        d=design_lqr(case)
        np.testing.assert_array_equal(r["gain_float32"],np.asarray(d.gain,dtype=np.float32))
        self.assertFalse(r["physical_verified"])
        self.assertEqual(r["design_length_mm"],300)
        self.assertEqual(r["cases"],405)
        self.assertEqual(r["stable_cases"],399)
        bad=[a for a in r["records"] if not a["stable"]]
        self.assertEqual(len(bad),6)
        self.assertTrue(all(a["length_mm"]==200 and a["delay_ticks"]==[5,5] for a in bad))
        self.assertGreater(r["worst"]["radius"],1)
        self.assertEqual(len(r["dense_cases"]),123)
        self.assertTrue(all(a["stable"] for a in r["dense_cases"]))
        self.assertEqual(len(r["time_response_cases"]),9)
        self.assertGreater(r["time_response_cases"][0]["saturation_ticks"],0)
        # 6秒で大角度に達していなくても、極半径が1以上なら安定とは扱わない。
        self.assertFalse(r["time_response_cases"][0]["stable"])
        self.assertTrue(r["time_response_cases"][-1]["stable"])

if __name__=="__main__": unittest.main()
