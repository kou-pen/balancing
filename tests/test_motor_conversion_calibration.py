"""人工CAN校正から6軸変換候補までの結合試験。実機値ではない。"""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from analyze_six_axis_bench import analyze
from test_analyze_six_axis_bench import fixture
from test_wheel_calibration import wheel_fixture
from calibrate_motor_conversion import derive


def inputs():
    _,leg_cfg=fixture()
    lines,cfg=wheel_fixture()
    cfg["leg_calibration"]=leg_cfg["leg_calibration"]
    report,_=analyze(lines,cfg)
    measured={}
    for name,slope in (("left_wheel",.5),("right_wheel",-.75)):
        def rows(levels,tag):
            return [dict(command_raw=n,wheel_torque_nm=slope*n*20/16384,
                         evidence=f"artificial-{name}-{tag}-{n}") for n in levels]
        measured[name]=dict(conditions="artificial stationary torque fixture",
                            max_error_nm=.001,fit=rows([-1024,-512,0,512,1024],"fit"),
                            validation=rows([-768,-256,0,256,768],"check"))
    return report,measured


class MotorConversionTests(unittest.TestCase):
    def test_combined_candidates(self):
        report,measured=inputs()
        result=derive(report,measured)
        self.assertFalse(result["verified"])
        cfg=result["MotorCommandConfig_candidate"]
        self.assertEqual([x["motorRevsPerJointRev"] for x in cfg["rs06"]],[1.5]*4)
        self.assertEqual([x["motorDirection"] for x in cfg["rs06"]],[1,-1,-1,1])
        self.assertEqual([x["wheelTorqueNmPerAmp"] for x in cfg["c620"]],[.5,.75])
        self.assertEqual([x["currentDirection"] for x in cfg["c620"]],[1,-1])
        for x in cfg["rs06"]:
            self.assertFalse(x["verified"])
            self.assertIsNone(x["maxAbsMotorTorqueNm"])
        for x in cfg["c620"]:
            self.assertFalse(x["verified"])
            self.assertIsNone(x["maxAbsCurrentA"])
        self.assertEqual(result["wheels"]["left_wheel"]["common_measured_abs_command_a"],768*20/16384)

    def test_direction_mismatch(self):
        report,measured=inputs()
        for group in ("fit","validation"):
            for r in measured["right_wheel"][group]:
                r["wheel_torque_nm"] *= -1
        with self.assertRaisesRegex(ValueError,"方向"):
            derive(report,measured)

    def test_zero_nonlinearity_independent_validation(self):
        for index in (0,2,4):
            report,measured=inputs()
            measured["left_wheel"]["validation"][index]["wheel_torque_nm"]+=.01
            with self.assertRaisesRegex(ValueError,"残差"):
                derive(report,measured)
        report,measured=inputs()
        measured["left_wheel"]["validation"][0]["evidence"]=measured["left_wheel"]["fit"][0]["evidence"]
        with self.assertRaisesRegex(ValueError,"重複"):
            derive(report,measured)

    def test_incomplete_invalid_measurements(self):
        report,measured=inputs()
        for raw in (True,16385,1.5):
            bad=copy.deepcopy(measured)
            bad["left_wheel"]["fit"][0]["command_raw"]=raw
            with self.assertRaises(ValueError):
                derive(report,bad)
        bad=copy.deepcopy(measured)
        del bad["left_wheel"]["fit"][0]
        with self.assertRaises(ValueError):
            derive(report,bad)
        bad=copy.deepcopy(measured)
        bad["left_wheel"]["fit"][0]["wheel_torque_nm"]=float("nan")
        with self.assertRaises(ValueError):
            derive(report,bad)
        bad=copy.deepcopy(measured)
        bad["right_wheel"]["conditions"]=""
        with self.assertRaises(ValueError):
            derive(report,bad)

    def test_prior_report_boundary(self):
        report,measured=inputs()
        for section in ("leg_calibration","wheel_calibration"):
            bad=copy.deepcopy(report);bad[section]=None
            with self.assertRaises(ValueError):
                derive(bad,measured)
        bad=copy.deepcopy(report);bad["verified"]=True
        with self.assertRaises(ValueError):
            derive(bad,measured)
        bad=copy.deepcopy(report);bad["leg_calibration"]["legs"]["left"]["drivingTeeth"]=0
        with self.assertRaises(ValueError):
            derive(bad,measured)

    def test_actual_cpp_converter(self):
        report,measured=inputs()
        cfg=derive(report,measured)["MotorCommandConfig_candidate"]
        # 実際に算出された係数をC++へ渡す。上限とverifiedは人工ホストfixtureだけ。
        # 製品設定には書かず、未認定候補が拒否されることも先に確認する。
        lines=['#include "balancing/control/controller/MotorCommand.hpp"',
               '#include <cassert>', '#include <cmath>', 'using namespace balancing;',
               'int main(){ MotorCommandConfig c{}; BalanceControlOutput input{};',
               'input.fixtureOnly=true; input.jointTorqueNm.fill(1.5f);',
               'input.wheelTorqueNm={.5f,.75f};']
        for i,x in enumerate(cfg["rs06"]):
            lines.append(f'c.rs06[{i}]={{{x["motorRevsPerJointRev"].hex()}f,{x["motorDirection"]}.0f,0.f,false}};')
        for i,x in enumerate(cfg["c620"]):
            lines.append(f'c.c620[{i}]={{{x["wheelTorqueNmPerAmp"].hex()}f,{x["currentDirection"]}.0f,0.f,false}};')
        lines += ['assert(MotorCommand(c).evaluate(input).status==CommandStatus::UnverifiedConfiguration);',
                  'for(auto& x:c.rs06){x.maxAbsMotorTorqueNm=2.f;x.verified=true;}',
                  'for(auto& x:c.c620){x.maxAbsCurrentA=2.f;x.verified=true;}',
                  'auto out=MotorCommand(c).evaluate(input);',
                  'assert(out.status==CommandStatus::Ready && out.fixtureOnly);']
        for i,x in enumerate(cfg["rs06"]):
            lines.append(f'assert(std::fabs(out.rs06[{i}].limitedMotorTorqueNm-({x["motorDirection"]}.0f))<1e-6f);')
        for i,x in enumerate(cfg["c620"]):
            lines.append(f'assert(std::fabs(out.c620[{i}].limitedCurrentA-({x["currentDirection"]}.0f))<1e-6f);')
        lines.append('}')
        app=ROOT/"firmware/f446/balancing_f446/App"
        with tempfile.TemporaryDirectory() as d:
            source,exe=Path(d)/"probe.cpp",Path(d)/"probe"
            source.write_text("\n".join(lines))
            subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror","-I",str(app/"Inc"),
                            str(source),str(app/"Src/balancing/control/controller/MotorCommand.cpp"),
                            "-o",str(exe)],check=True,timeout=30)
            subprocess.run([str(exe)],check=True,timeout=5)

    def test_cli(self):
        report,measured=inputs()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/"report.json").write_text(json.dumps(report))
            (p/"measured.json").write_text(json.dumps(measured))
            cmd=[sys.executable,str(ROOT/"tools/calibrate_motor_conversion.py"),str(p/"report.json"),
                 str(p/"measured.json"),"--output",str(p/"out.json")]
            result=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            original=(p/"out.json").read_bytes()
            self.assertEqual(len(json.loads(original)["input_sha256"]["calibration_report"]),64)
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertEqual((p/"out.json").read_bytes(),original)
            (p/"out.json").unlink()
            (p/"measured.json").write_text((ROOT/"tools/motor_conversion_calibration.example.json").read_text())
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            self.assertFalse((p/"out.json").exists())

if __name__=="__main__":
    unittest.main()
