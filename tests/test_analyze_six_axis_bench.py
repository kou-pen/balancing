"""人工6軸CAN記録。実物のID・歯数・角度・静止条件ではない。"""
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import csv

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from analyze_six_axis_bench import analyze, AXES, LEGS, WHEELS

SIGNS=(1,-1,-1,1)
ZERO=(.3,-.2,1.1,-1.3)
OFF=(.8,-.7,.9,-.6)
RATIO=2/3


def quantize(v, lim):
    return round((v+lim)*65535/(2*lim))


def fixture():
    axes={a:dict(interface="vcan0",motor_id=i+11,host_id=90,speed_range=50)
          for i,a in enumerate(LEGS)}
    axes.update({a:dict(interface="vcan1",motor_id=i+1) for i,a in enumerate(WHEELS)})
    poses=[]
    lines=[]
    for pose in range(3):
        # 三姿勢、4関節は符号・オフセットを独立に与える。
        q=[OFF[i]+(.2+0.03*i)*pose for i in range(4)]
        poses.append(dict(start_s=f"179000000{pose}.000000",end_s=f"179000000{pose}.006000",
                          evidence=f"artificial-{pose}",joint_rad=dict(zip(LEGS,q))))
        for sample in range(4):
            for i,axis in enumerate(AXES):
                t=f"179000000{pose}.{sample*2000+i:06d}"
                # 最後の軸を含む時刻窓を設定し、同じ絶対時計で保存。
                if i<4:
                    motor=ZERO[i]+SIGNS[i]*(q[i]-OFF[i])/RATIO
                    raw=quantize(motor,4*math.pi)
                    kind=2 if sample%2==0 else 24
                    cid=(kind<<24)|((i+11)<<8)|90
                    lines.append(f"({t}) vcan0 {cid:08X}#{raw:04X}80008000012C")
                else:
                    lines.append(f"({t}) vcan1 {0x201+i-4:03X}#1000000000001E00")
        poses[-1]["end_s"]=f"179000000{pose}.006010"
    config=dict(axes=axes,leg_calibration=dict(max_gap_s=.0021,min_samples=4,
              max_speed_rad_s=.005,max_angle_span_rad=.001,max_joint_error_rad=.001,
              min_joint_travel_rad=.2,teeth=dict(left=dict(driving=16,driven=24),
              right=dict(driving=16,driven=24)),poses=poses))
    return lines,config


class SixAxisTests(unittest.TestCase):
    def test_calibrate_sign_zero_and_evidence(self):
        lines,cfg=fixture()
        report,samples=analyze(lines,cfg)
        self.assertFalse(report["verified"])
        cand=report["leg_calibration"]
        self.assertFalse(cand["verified"])
        for side,offset in (("left",0),("right",2)):
            r=cand["legs"][side]
            self.assertFalse(r["calibrated"])
            self.assertEqual(r["direction"],list(SIGNS[offset:offset+2]))
            for i in range(2):
                self.assertAlmostEqual(r["motorZeroRad"][i],ZERO[offset+i],places=3)
                self.assertEqual(r["jointOffsetRad"][i],OFF[offset+i])
                self.assertLess(r["max_error_rad"][i],.0003)
        self.assertEqual(len(cand["poses"]),3)
        self.assertEqual(report["origin_timestamp_s"],"1790000000.000000")
        self.assertEqual(samples["right_wheel"][0][1]["elapsed_s"].as_tuple().exponent,-6)
        self.assertEqual(str(samples["right_wheel"][0][1]["elapsed_s"]),"0.000005")
        for a in AXES:
            self.assertEqual(report["statistics"][a]["count"],12)
        self.assertEqual(report["statistics"]["left_a"]["report_types"]["24"]["count"],6)
        self.assertNotIn("effort_nm",samples["left_wheel"][0][1])

    def test_mapping_and_missing_axis(self):
        lines,cfg=fixture()
        cfg["axes"]["right_b"]["motor_id"]=11
        with self.assertRaisesRegex(ValueError,"複数軸"):
            analyze(lines,cfg)
        lines,cfg=fixture()
        with self.assertRaisesRegex(ValueError,"未観測軸"):
            analyze([x for x in lines if "202#" not in x],cfg)
        cfg["axes"]["left_wheel"]["interface"]="vcan0"
        with self.assertRaisesRegex(ValueError,"CAN1/2"):
            analyze(lines,cfg)

    def test_malformed_and_reversed(self):
        lines,cfg=fixture()
        for changed in (lines[0][:-2],lines[0].replace("#","##"),lines[0].split("#")[0]+"#R8"):
            with self.assertRaisesRegex(ValueError,"不正フレーム"):
                analyze([changed,*lines[1:]],cfg)
        with self.assertRaisesRegex(ValueError,"逆行"):
            analyze([lines[1],lines[0],*lines[2:]],cfg)
        # 無関係の送信フレームは観測として数えない。
        report,_=analyze(["(0) vcan1 200#0000000000000000",*lines],cfg)
        self.assertEqual(report["statistics"]["left_wheel"]["count"],12)

    def test_static_conditions(self):
        lines,cfg=fixture()
        # Running / fault / 未確認速度レンジ / 速度逸脱 / 角変動。
        for changed in (lines[0].replace("02000B5A","02800B5A"),
                        lines[0].replace("02000B5A","02010B5A"),
                        lines[0].replace("80008000","FFFF8000")):
            self.assertNotEqual(changed,lines[0])
            with self.assertRaisesRegex(ValueError,"条件不成立"):
                analyze([changed,*lines[1:]],cfg)
        c=copy.deepcopy(cfg);del c["axes"]["left_a"]["speed_range"]
        with self.assertRaisesRegex(ValueError,"条件不成立"):
            analyze(lines,c)
        c=copy.deepcopy(cfg);c["leg_calibration"]["max_gap_s"]=.001
        with self.assertRaisesRegex(ValueError,"間隔"):
            analyze(lines,c)
        with self.assertRaisesRegex(ValueError,"不足"):
            analyze(lines[1:],cfg)
        changed=lines[0].split("#")[0]+"#FFFF80008000012C"
        with self.assertRaisesRegex(ValueError,"角度変動"):
            analyze([changed,*lines[1:]],cfg)

    def test_no_hidden_report_or_duplicate_static_samples(self):
        lines,cfg=fixture()
        c=copy.deepcopy(cfg);c["axes"]["left_a"]["report_type"]=2
        with self.assertRaisesRegex(ValueError,"両方収録"):
            analyze(lines,c)
        with self.assertRaisesRegex(ValueError,"時刻が重複"):
            analyze([lines[0],*lines],cfg)
        c=copy.deepcopy(cfg);c["axes"]["left_wheel"]["motor_id"]=2;c["axes"]["right_wheel"]["motor_id"]=1
        with self.assertRaisesRegex(ValueError,"左ID1"):
            analyze(lines,c)

    def test_bad_reference_or_gear(self):
        lines,cfg=fixture()
        c=copy.deepcopy(cfg);c["leg_calibration"]["teeth"]["left"]["driven"]=20
        with self.assertRaisesRegex(ValueError,"一意"):
            analyze(lines,c)
        c=copy.deepcopy(cfg)
        for p in c["leg_calibration"]["poses"]:
            p["joint_rad"]["left_a"]=.8
        with self.assertRaisesRegex(ValueError,"移動量不足"):
            analyze(lines,c)
        c=copy.deepcopy(cfg);c["leg_calibration"]["poses"][1]["start_s"]=c["leg_calibration"]["poses"][0]["start_s"]
        with self.assertRaisesRegex(ValueError,"重複"):
            analyze(lines,c)

    def test_cli_common_time_no_overwrite(self):
        lines,cfg=fixture()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/"record.log").write_text("\n".join(lines))
            (p/"config.json").write_text(json.dumps(cfg))
            cmd=[sys.executable,str(ROOT/"tools/analyze_six_axis_bench.py"),
                 str(p/"record.log"),"--config",str(p/"config.json"),"--output",str(p/"out")]
            r=subprocess.run(cmd,capture_output=True,text=True)
            self.assertEqual(r.returncode,0,r.stderr)
            with (p/"out/six_axes.csv").open() as f:
                rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),72)
            self.assertEqual([r["axis"] for r in rows[:6]],list(AXES))
            self.assertEqual(rows[5]["elapsed_s"],"0.000005")
            self.assertEqual(rows[6]["interval_s"],"0.002000")
            self.assertNotEqual(subprocess.run(cmd,capture_output=True).returncode,0)
            # 失敗入力は出力ディレクトリを作らない。
            (p/"record.log").write_text(lines[0])
            self.assertNotEqual(subprocess.run(cmd[:-1]+[str(p/"bad")],capture_output=True).returncode,0)
            self.assertFalse((p/"bad").exists())

    def test_observation_only(self):
        lines,cfg=fixture();del cfg["leg_calibration"]
        report,_=analyze(lines,cfg)
        self.assertIsNone(report["leg_calibration"])


if __name__=="__main__":
    unittest.main()