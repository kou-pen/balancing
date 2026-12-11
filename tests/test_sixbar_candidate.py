"""CAD六節リンク候補の閉形式とLUTの数値試験。実機認定ではない。"""
import math
import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from sixbar_candidate import analytic, sin_lut, spring_length_and_derivative, comparison
from physical_candidate import geometry, derive

class SixbarCandidateTests(unittest.TestCase):
    def test_dense_comparison(self):
        report=comparison()
        self.assertFalse(report["physical_verified"])
        self.assertEqual(report["poses"],24321)
        self.assertEqual(report["table_bytes"],3604)
        e=report["max_errors"]
        self.assertLess(e["lut_length_m"],5e-7)
        self.assertLess(e["lut_foot_m"],1e-6)
        self.assertLess(e["lut_jacobian"],2e-7)
        self.assertLess(e["sin_lut_abs"],1e-6)
        self.assertLess(e["spring_length_m"],1e-12)
        self.assertLess(e["spring_derivative"],1e-8)

    def test_branch_and_invalid(self):
        # 校正前の別分岐・過大角・非有限値を黙って有効化しない。
        for q in ((-.8,.8),(0.,0.),(math.nan,0.),(4.,0.)):
            with self.subTest(q=q),self.assertRaises(ValueError):analytic(*q)
        for a in (math.nan,math.inf,7.):
            with self.assertRaises(ValueError):sin_lut(a)

    def test_velocity_and_work(self):
        # 仮想仕事の保存を確認し、トルク変換の転置と角度の符号を検証。
        for length in (.21,.30,.39):
            d=math.acos(length/.44)
            theta=.15
            q=np.array([theta+d,theta-d])
            v=np.array([.7,-.4])
            L,t,w,J=analytic(*q,True)
            e=1e-4
            def state(q):
                l,t,_,_=analytic(*q)
                return np.array([l,t])
            np.testing.assert_allclose(J@v,(state(q+e*v)-state(q-e*v))/(2*e),atol=5e-4)
            f=np.array([100.,3.])
            self.assertAlmostEqual(float(f@(J@v)),float((J.T@f)@v),places=10)

    def test_spring_endpoints(self):
        for L in (.2,.3,.4):
            ell,dl=spring_length_and_derivative(L)
            self.assertAlmostEqual(ell,geometry(L)["spring_length"],places=12)
            self.assertTrue(math.isfinite(dl))
            self.assertIsNotNone(derive({"length":L})[2]["spring_support"])

if __name__=="__main__":
    unittest.main()
