"""人工C620連続カウントと外部車輪測定からの候補。実機値ではない。"""
import copy
from decimal import Decimal
import math
import json
import subprocess
import tempfile
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from analyze_six_axis_bench import analyze, WHEELS
from test_analyze_six_axis_bench import fixture


def wheel_fixture():
    lines, cfg = fixture()
    cfg["leg_calibration"] = None
    cfg["wheel_calibration"] = {}
    for side, axis in enumerate(WHEELS):
        ratio, radius, sign = (20, .05, 1) if side == 0 else (24, .052, -1)
        c = dict(max_capture_gap_us=15000, max_rotor_rpm=1000,
                 speed_bound_evidence="artificial independent bound",
                 transport_evidence="artificial complete capture",
                 min_abs_wheel_turns=.08, min_samples=5,
                 max_rpm_integral_error_turns=.001, max_ratio_relative_error=.005,
                 max_radius_relative_error=.005, trials=[])
        for trial, steps in enumerate((24, 32, 16 if side==0 else 24)):
            forward = -1 if trial==1 else 1
            direction = forward*sign
            start = Decimal(1790000010 + 2*trial) + Decimal(side)/1000
            end = start + Decimal(steps)/100
            turns = forward*steps/8/ratio
            c["trials"].append(dict(start_s=str(start), end_s=str(end),wheel_turns=turns,
                                     distance_m=turns*math.tau*radius,evidence=f"artificial-{trial}"))
            for i in range(steps+1):
                t = start + Decimal(i)/100
                raw = (7700+direction*i*1024)%8192
                rpm = (direction*750)&65535
                lines.append(f"({t}) vcan1 {0x201+side:03X}#{raw:04X}{rpm:04X}00001E00")
        cfg["wheel_calibration"][axis]=c
    lines.sort(key=lambda x:Decimal(x.split(")")[0][1:]))
    return lines,cfg


def change_frame(lines, timestamp, axis, data):
    cid="201" if axis=="left_wheel" else "202"
    prefix=f"({timestamp}) vcan1 {cid}#"
    found=[i for i,l in enumerate(lines) if l.startswith(prefix)]
    assert len(found)==1,(prefix,found)
    result=lines[:]
    result[found[0]]=prefix+data
    return result


class WheelCalibrationTests(unittest.TestCase):
    def test_independent_signed_ratio_radius_and_wrap(self):
        lines,cfg=wheel_fixture()
        report,_=analyze(lines,cfg)
        self.assertFalse(report["verified"])
        result=report["wheel_calibration"]
        self.assertFalse(result["verified"])
        for axis,ratio,radius,sign in zip(WHEELS,(20,24),(.05,.052),(1,-1)):
            r=result["wheels"][axis]
            self.assertFalse(r["odometry"]["verified"])
            self.assertFalse(r["continuity"]["verified"])
            self.assertAlmostEqual(r["odometry"]["wheelRadiusM"],radius)
            self.assertAlmostEqual(r["odometry"]["motorRevsPerWheelRev"],ratio)
            self.assertEqual(r["odometry"]["direction"],sign)
            self.assertEqual(r["continuity"]["maxCaptureGapUs"],15000)
            self.assertEqual(r["trials"][0]["rotor_delta_counts"],sign*24*1024)
            self.assertEqual(r["trials"][1]["rotor_delta_counts"],-sign*32*1024)
            self.assertAlmostEqual(r["trials"][0]["rpm_integral_error_turns"],0)
            self.assertEqual(r["trials"][0]["max_abs_delta_count"],1024)

    def test_missing_measurement_and_wrong_direction(self):
        lines,cfg=wheel_fixture()
        for field in ("wheel_turns","distance_m","evidence"):
            c=copy.deepcopy(cfg)
            del c["wheel_calibration"]["left_wheel"]["trials"][0][field]
            with self.assertRaises(KeyError): analyze(lines,c)
        c=copy.deepcopy(cfg);t=c["wheel_calibration"]["left_wheel"]["trials"][0]
        t["distance_m"]*=-1
        with self.assertRaisesRegex(ValueError,"符号不一致"): analyze(lines,c)
        c=copy.deepcopy(cfg);t=c["wheel_calibration"]["left_wheel"]["trials"][1]
        t["distance_m"]*=-1;t["wheel_turns"]*=-1
        with self.assertRaisesRegex(ValueError,"両方向"): analyze(lines,c)
        c=copy.deepcopy(cfg);t=c["wheel_calibration"]["left_wheel"]["trials"][0]
        t["distance_m"]*=-1;t["wheel_turns"]*=-1
        with self.assertRaisesRegex(ValueError,"回転方向"): analyze(lines,c)

    def test_speed_and_gap_limits(self):
        lines,cfg=wheel_fixture()
        for gap in (0,20001,False):
            c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["max_capture_gap_us"]=gap
            with self.assertRaisesRegex(ValueError,"取得間隔上限"): analyze(lines,c)
        c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["max_rotor_rpm"]=2000
        with self.assertRaisesRegex(ValueError,"半周未満"): analyze(lines,c)
        c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["max_capture_gap_us"]=10000
        with self.assertRaisesRegex(ValueError,"取得間隔超過"): analyze(lines,c)
        c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["max_rotor_rpm"]=700
        with self.assertRaisesRegex(ValueError,"報告RPM"): analyze(lines,c)
        c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["speed_bound_evidence"]=""
        with self.assertRaisesRegex(ValueError,"証跡"): analyze(lines,c)

    def test_explicit_bus_error_and_transport_evidence(self):
        lines,cfg=wheel_fixture()
        c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["transport_evidence"]=""
        with self.assertRaisesRegex(ValueError,"記録欠落"): analyze(lines,c)
        with self.assertRaisesRegex(ValueError,"エラーフレーム"):
            analyze([*lines,"(1790000099.0) vcan1 20000004#0000000000000000"],cfg)
        # 受信観測のみではエラー記録を速度・角度報告として扱わない。
        del cfg["wheel_calibration"]
        report,_=analyze([*lines,"(1790000099.0) vcan1 20000004#0000000000000000"],cfg)
        self.assertIsNone(report["wheel_calibration"])

    def test_discontinuity_no_interpolation(self):
        lines,cfg=wheel_fixture()
        start=Decimal(cfg["wheel_calibration"]["left_wheel"]["trials"][0]["start_s"])
        idx=next(i for i,l in enumerate(lines) if l.startswith(f"({start+Decimal('.01')}) vcan1 201#"))
        with self.assertRaisesRegex(ValueError,"取得間隔超過"): analyze(lines[:idx]+lines[idx+1:],cfg)
        with self.assertRaisesRegex(ValueError,"重複時刻"): analyze(lines[:idx]+[lines[idx]]+lines[idx:],cfg)
        c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["trials"][0]["start_s"]=str(start+Decimal(".001"))
        with self.assertRaisesRegex(ValueError,"端点報告"): analyze(lines,c)
        # 半周の境界と、半周未満だが独立速度上限を超えるジャンプ。
        half=(7700+4096)%8192
        changed=change_frame(lines,start+Decimal(".01"),"left_wheel",f"{half:04X}02EE00001E00")
        with self.assertRaisesRegex(ValueError,"巻数不定"): analyze(changed,cfg)
        bad=(7700+3000)%8192
        changed=change_frame(lines,start+Decimal(".01"),"left_wheel",f"{bad:04X}02EE00001E00")
        with self.assertRaisesRegex(ValueError,"速度上限と矛盾"): analyze(changed,cfg)

    def test_rpm_integral_and_repeatability(self):
        lines,cfg=wheel_fixture()
        start=Decimal(cfg["wheel_calibration"]["left_wheel"]["trials"][0]["start_s"])
        changed=change_frame(lines,start+Decimal(".01"),"left_wheel",f"{(7700+1024)%8192:04X}000000001E00")
        with self.assertRaisesRegex(ValueError,"RPM積分"): analyze(changed,cfg)
        for field in ("wheel_turns","distance_m"):
            c=copy.deepcopy(cfg);c["wheel_calibration"]["left_wheel"]["trials"][0][field]*=1.1
            with self.assertRaisesRegex(ValueError,"減速比/有効半径"): analyze(lines,c)

    def test_cli_combined_leg_and_wheel_candidates(self):
        lines,cfg=wheel_fixture()
        _,original=fixture();cfg["leg_calibration"]=original["leg_calibration"]
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp);(p/"record.log").write_text("\n".join(lines));(p/"config.json").write_text(json.dumps(cfg))
            script=Path(__file__).resolve().parents[1]/"tools/analyze_six_axis_bench.py"
            run=subprocess.run([sys.executable,str(script),str(p/"record.log"),"--config",str(p/"config.json"),"--output",str(p/"out")],capture_output=True,text=True)
            self.assertEqual(run.returncode,0,run.stderr)
            report=json.loads((p/"out/report.json").read_text())
            self.assertFalse(report["leg_calibration"]["verified"])
            self.assertFalse(report["wheel_calibration"]["verified"])
            self.assertTrue((p/"out/six_axes.csv").exists())

    def test_optional_observation_only(self):
        lines,cfg=wheel_fixture();del cfg["wheel_calibration"]
        report,_=analyze(lines,cfg)
        self.assertIsNone(report["wheel_calibration"])


if __name__=="__main__":
    unittest.main()