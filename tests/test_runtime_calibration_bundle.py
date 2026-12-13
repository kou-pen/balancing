"""既存校正→設定統合。実機値を使用しない。"""
import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from test_motor_conversion_calibration import inputs
from calibrate_motor_conversion import derive
from assemble_runtime_calibration import assemble,sha


def sources():
    six,measured=inputs()
    torque=derive(six,measured)
    raw=json.dumps(six).encode()
    torque["input_sha256"]={"calibration_report":sha(raw)}
    return six,torque,raw


def adc_fixture():
    cfg={"verified":False}
    channels={}
    for name,scale,offset in (("battery",.125,0),("driveBus",.0625,0),("current",-.25,10)):
        cal=dict(minCount=20,maxCount=80,scale=scale,offset=offset)
        cfg[name]=cal.copy()
        channels[name]=dict(AdcCalibration=cal.copy(),verified=False)
    return dict(schema=1,verified=False,PowerMonitorConfig_candidate=cfg,channels=channels)


class RuntimeBundleTests(unittest.TestCase):
    def test_partial_integration(self):
        s,t,r=sources()
        result=assemble(s,t,sha(r))
        self.assertFalse(result["verified"])
        self.assertFalse(result["production_ready"])
        self.assertIsNone(result["PowerMonitorConfig_candidate"])
        self.assertIsNone(result["model"])
        cfg=result["F446RuntimeConfig_candidate"]
        self.assertEqual(cfg["drive"]["controller"],{})
        self.assertEqual(cfg["drive"]["converter"],t["MotorCommandConfig_candidate"])
        self.assertEqual([l["motor"]["direction"] for l in cfg["drive"]["estimator"]["legs"]],[[1,-1],[-1,1]])
        self.assertFalse(cfg["drive"]["estimator"]["legs"][0]["motor"]["calibrated"])
        self.assertEqual(cfg["drive"]["estimator"]["legs"][0]["model"],"CadSixbarCandidate")
        self.assertEqual([w["direction"] for w in cfg["drive"]["estimator"]["wheels"]],[1,-1])
        self.assertEqual(cfg["motors"]["wheelContinuity"],[dict(maxCaptureGapUs=15000,verified=False)]*2)
        self.assertNotIn("arm",cfg["drive"])
        self.assertIn("drive.controller.lqr: 実測物理入力とゲイン算出",result["pending"])

    def test_hash_and_recalculation(self):
        s,t,r=sources()
        with self.assertRaisesRegex(ValueError,"SHA256"):
            assemble(s,t,sha(r+b" "))
        for key,value in (("wheelTorqueNmPerAmp",.7),("verified",True),("maxAbsCurrentA",2.)):
            bad=copy.deepcopy(t)
            bad["MotorCommandConfig_candidate"]["c620"][0][key]=value
            with self.assertRaisesRegex(ValueError,"再計算"):
                assemble(s,bad,sha(r))
        bad=copy.deepcopy(t)
        bad["wheels"]["left_wheel"]["validation"][0]["wheel_torque_nm"]+=.1
        with self.assertRaises(ValueError):
            assemble(s,bad,sha(r))

    def test_wheel_continuity(self):
        s,t,r=sources()
        s["wheel_calibration"]["wheels"]["left_wheel"]["max_rotor_rpm"]=3000
        digest=sha(json.dumps(s).encode())
        t["input_sha256"]["calibration_report"]=digest
        with self.assertRaisesRegex(ValueError,"半周"):
            assemble(s,t,digest)

    def test_wheel_continuity_boundary(self):
        # 小数RPMの半周境界で、元の校正器と同じ十進判定を要求する。
        # 917usの境界直下は従来のfloat乗算で30.0に丸められる。
        # 1457usの境界直上は逆に29.999999999999996へ丸められる。
        for gap,rpm,accepted in ((15000,2000.,False),
                                 (15000,1999.9999999999998,True),
                                 (917,32715.376226826607,True),
                                 (917,32715.37622682661,False),
                                 (1457,20590.25394646534,False)):
            with self.subTest(gap=gap,rpm=rpm):
                s,t,_=sources()
                w=s["wheel_calibration"]["wheels"]["left_wheel"]
                w["max_rotor_rpm"]=rpm
                w["continuity"]["maxCaptureGapUs"]=gap
                digest=sha(json.dumps(s).encode())
                t["input_sha256"]["calibration_report"]=digest
                if accepted:
                    out=assemble(s,t,digest)
                    self.assertEqual(out["F446RuntimeConfig_candidate"]["motors"]["wheelContinuity"][0],
                                     dict(maxCaptureGapUs=gap,verified=False))
                else:
                    with self.assertRaisesRegex(ValueError,"半周"):
                        assemble(s,t,digest)

    def test_adc(self):
        s,t,r=sources();a=adc_fixture()
        cfg=assemble(s,t,sha(r),adc=a)["PowerMonitorConfig_candidate"]
        self.assertEqual(cfg,a["PowerMonitorConfig_candidate"])
        self.assertNotIn("maxAbsCurrentA",cfg)
        for key,val in (("minCount",-1),("maxCount",4096),("scale",0)):
            bad=copy.deepcopy(a);bad["PowerMonitorConfig_candidate"]["battery"][key]=val
            with self.assertRaises(ValueError):
                assemble(s,t,sha(r),adc=bad)
        bad=copy.deepcopy(a);bad["channels"]["current"]["AdcCalibration"]["offset"]=9
        with self.assertRaisesRegex(ValueError,"二重記録"):
            assemble(s,t,sha(r),adc=bad)

    @unittest.skipUnless(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"),
                         "既存設計ツールのNumPy/SciPyが未導入")
    def test_physical_and_lqr(self):
        from physical_candidate import DEFAULTS,derive as physical_derive
        s,t,r=sources()
        p=DEFAULTS.copy();p["radius"]=.051
        _,_,info=physical_derive(p)
        spec=dict(parameters=p,measured_mass_kg=float(info["total_mass"]),mass_tolerance_kg=.01,
                  radius_tolerance_m=.002,max_position_error_m=.1,evidence="artificial")
        result=assemble(s,t,sha(r),physical=spec)
        lqr=result["F446RuntimeConfig_candidate"]["drive"]["controller"]["lqr"]
        self.assertFalse(lqr["verified"])
        self.assertEqual([len(row) for row in lqr["gain"]],[6,6])
        self.assertLess(result["model"]["pole_radius_float32_gain"],1.)
        self.assertAlmostEqual(result["model"]["modeled_mass_kg"],13.98535)
        # 測定された総質量だけを変えてもモデル内訳を自動スケールしない。
        for key,val,pattern in (("measured_mass_kg",20.,"総質量"),("radius_tolerance_m",.0001,"半径")):
            with self.assertRaisesRegex(ValueError,pattern):
                assemble(s,t,sha(r),physical={**spec,key:val})
        incomplete=copy.deepcopy(spec);del incomplete["parameters"]["body_inertia"]
        with self.assertRaisesRegex(ValueError,"全パラメータ"):
            assemble(s,t,sha(r),physical=incomplete)
        # 物理内訳が変更された場合は実際のLQRを再計算する。
        changed=copy.deepcopy(spec);changed["parameters"]["body_inertia"]*=1.2
        new=assemble(s,t,sha(r),physical=changed)
        self.assertNotEqual(new["F446RuntimeConfig_candidate"]["drive"]["controller"]["lqr"]["gain"],lqr["gain"])

    @unittest.skipUnless(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"),
                         "既存設計ツールのNumPy/SciPyが未導入")
    def test_measured_component_masses(self):
        from physical_candidate import DEFAULTS,derive as physical_derive
        s,t,r=sources()
        # 人工実測値。リンクと車輪の質量を変更し、CAD片脚/全体質量も明示。
        p={**DEFAULTS,"radius":.051,"wheel_mass":.54,"leg1_mass":.13,
           "leg6_mass":.09,"leg_assembly":2.11223,"cad_mass":10.53425}
        expected=14.18535
        _,_,info=physical_derive(p)
        self.assertAlmostEqual(info["unclassified_leg_mass_each"],1.15278,places=10)
        self.assertAlmostEqual(info["total_mass"],expected,places=10)
        spec=dict(parameters=p,measured_mass_kg=expected,mass_tolerance_kg=.001,
                  radius_tolerance_m=.002,max_position_error_m=.1,evidence="artificial")
        out=assemble(s,t,sha(r),physical=spec)
        self.assertAlmostEqual(out["model"]["modeled_mass_kg"],expected,places=10)
        self.assertLess(out["model"]["pole_radius_float32_gain"],1.)
        self.assertFalse(out["verified"])
        # 実測部品の和がアセンブリを超える場合は拒否。
        with self.assertRaisesRegex(ValueError,"CAD質量"):
            physical_derive({**p,"wheel_mass":2.})

    @unittest.skipUnless(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"),
                         "既存設計ツールのNumPy/SciPyが未導入")
    def test_generated_lqr_against_cpp(self):
        import numpy as np
        from physical_candidate import DEFAULTS
        s,t,r=sources()
        p={**DEFAULTS,"radius":.051,"wheel_mass":.54,"leg1_mass":.13,
           "leg6_mass":.09,"leg_assembly":2.11223,"cad_mass":10.53425}
        spec=dict(parameters=p,measured_mass_kg=14.18535,mass_tolerance_kg=.001,
                  radius_tolerance_m=.002,max_position_error_m=.1,evidence="artificial")
        report=assemble(s,t,sha(r),physical=spec)
        cfg=report["F446RuntimeConfig_candidate"]["drive"]["controller"]["lqr"]
        self.assertFalse(cfg["verified"])
        # 実際の生成JSONの係数・平衡値を単精度C++に渡す。製品設定は変更しない。
        def lit(x):
            return float(x).hex()+"f"
        def values(xs):
            return ",".join(lit(x) for x in xs)
        gain=np.asarray(cfg["gain"],dtype=np.float32)
        eq=np.asarray(cfg["equilibrium"],dtype=np.float32)
        target=np.asarray([cfg["equilibrium_theta_rad"],0.,.04,0.,
                           cfg["equilibrium_pitch_rad"],0.],dtype=np.float32)
        max_error=np.float32(cfg["max_position_error_m"])
        lines=['#include "balancing/control/controller/BalanceControl.hpp"',
               '#include <cassert>', '#include <cmath>', 'using namespace balancing;',
               'int main(){ LqrConfig cfg{}; LqrTorque out{};']
        for i,row in enumerate(gain):
            lines.append(f'cfg.gain[{i}]={{{values(row)}}};')
        lines.extend([f'cfg.equilibrium={{{values(eq)}}};',
                      f'cfg.max_position_error_m={lit(max_error)};',
                      f'cfg.equilibrium_theta_rad={lit(target[0])};',
                      f'cfg.equilibrium_pitch_rad={lit(target[4])};',
                      f'LqrState target={{{values(target)}}};',
                      'out={1.f,1.f};',
                      'assert(!balance_math::computeLqr(cfg,target,target,out));',
                      'assert(out.wheel_total_nm==0.f && out.hip_total_nm==0.f);',
                      # 人工ホスト計算に限り検証フラグをセットして純数学を比較。
                      'cfg.verified=true;'])
        offsets=[np.zeros(6,dtype=np.float32)]
        for i in range(6):
            for direction in (-1,1):
                delta=np.zeros(6,dtype=np.float32)
                delta[i]=direction*.025
                offsets.append(delta)
        offsets.extend([np.asarray([.03,-.04,.25,.02,-.01,.05],dtype=np.float32),
                        np.asarray([-.03,.04,-.25,-.02,.01,-.05],dtype=np.float32)])
        for delta in offsets:
            state=np.asarray(target+delta,dtype=np.float32)
            # 行列積による独立比較。C++逐次float累算との差は小さな許容差で扱う。
            error=state-target
            error[2]=np.clip(error[2],-max_error,max_error)
            expected=eq.astype(float)-gain.astype(float)@error.astype(float)
            lines.extend(['{',f'LqrState state={{{values(state)}}};',
                          'assert(balance_math::computeLqr(cfg,state,target,out));',
                          f'assert(std::fabs(out.wheel_total_nm-({lit(expected[0])}))<2e-5f);',
                          f'assert(std::fabs(out.hip_total_nm-({lit(expected[1])}))<2e-5f);',
                          '}'])
        lines.append('}')
        app=ROOT/"firmware/f446/balancing_f446/App"
        with tempfile.TemporaryDirectory() as d:
            source,exe=Path(d)/"lqr_probe.cpp",Path(d)/"lqr_probe"
            source.write_text("\n".join(lines))
            subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror",
                            "-ffp-contract=off","-fsanitize=undefined",
                            "-fno-sanitize-recover=undefined","-I",str(app/"Inc"),
                            str(source),str(app/"Src/balancing/control/controller/BalanceControl.cpp"),
                            str(app/"Src/balancing/control/estimator/LegKinematics.cpp"),
                            "-o",str(exe)],check=True,timeout=30)
            subprocess.run([str(exe)],check=True,timeout=5)

    def test_cli(self):
        s,t,r=sources()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/"six.json").write_bytes(r)
            (p/"torque.json").write_text(json.dumps(t))
            (p/"adc.json").write_text(json.dumps(adc_fixture()))
            cmd=[sys.executable,str(ROOT/"tools/assemble_runtime_calibration.py"),str(p/"six.json"),
                 str(p/"torque.json"),"--adc-report",str(p/"adc.json"),"--output",str(p/"out.json")]
            done=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(done.returncode,0,done.stderr)
            original=(p/"out.json").read_bytes()
            self.assertEqual(json.loads(original)["input_sha256"]["six_axis_report"],sha(r))
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertEqual((p/"out.json").read_bytes(),original)
            (p/"out.json").unlink()
            (p/"six.json").write_bytes(r+b" ")
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertFalse((p/"out.json").exists())


if __name__=="__main__":
    unittest.main()
