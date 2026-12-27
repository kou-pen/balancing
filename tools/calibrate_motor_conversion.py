#!/usr/bin/env python3
"""Measured six-axis conversion candidates; no hardware I/O or production config writes."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct

WHEELS = ("left_wheel", "right_wheel")


def number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(name + ": 有限数が必要")
    return float(value)


def f32(value):
    value = struct.unpack("<f", struct.pack("<f", value))[0]
    if not math.isfinite(value):
        raise ValueError("float32範囲外")
    return value


def sign(value):
    if type(value) not in (int, float) or value not in (-1, 1):
        raise ValueError("方向は±1")
    return int(value)


def candidate(data):
    if not isinstance(data, dict) or data.get("verified") is not False:
        raise ValueError("未認定の既存校正候補が必要")
    return data


def rows(data, name):
    if not isinstance(data, list):
        raise ValueError(name + ": 測定リストが必要")
    output = []
    for row in data:
        if not isinstance(row, dict) or set(row) != {"command_raw", "wheel_torque_nm", "evidence"}:
            raise ValueError(name + ": command_raw/wheel_torque_nm/evidenceが必要")
        raw = row["command_raw"]
        if type(raw) is not int or abs(raw) > 16384:
            raise ValueError("C620指令rawは-16384..16384")
        e = row["evidence"]
        if not isinstance(e, str) or not e.strip():
            raise ValueError("計器・送信記録の証跡が必要")
        torque = number(row["wheel_torque_nm"], "wheel_torque_nm")
        output.append(dict(command_raw=raw, command_a=raw*20/16384,
                           wheel_torque_nm=torque, evidence=e.strip()))
    # 0と正負各2段以上。ゼロ近傍、符号、非線形性を同時に検査する。
    raw = {r["command_raw"] for r in output}
    if 0 not in raw or sum(x>0 for x in raw)<2 or sum(x<0 for x in raw)<2:
        raise ValueError(name + ": ゼロと正負各2段以上が必要")
    return output


def wheel_fit(spec, expected_sign):
    if not isinstance(spec, dict) or set(spec) != {"conditions", "max_error_nm", "fit", "validation"}:
        raise ValueError("車輪の測定条件・許容誤差・fit/validationが必要")
    conditions = spec["conditions"]
    if not isinstance(conditions, str) or not conditions.strip():
        raise ValueError("測定治具・速度/温度/電圧等の条件が必要")
    tolerance = number(spec["max_error_nm"], "max_error_nm")
    if tolerance <= 0:
        raise ValueError("正の許容誤差が必要")
    fit, check = rows(spec["fit"], "fit"), rows(spec["validation"], "validation")
    if {r["evidence"] for r in fit} & {r["evidence"] for r in check}:
        raise ValueError("独立検証記録が重複")
    # MotorCommandはオフセットなしの比例換算。摩擦による切片を隠して採用しない。
    slope = math.fsum(r["command_a"]*r["wheel_torque_nm"] for r in fit)/math.fsum(
        r["command_a"]**2 for r in fit)
    magnitude = f32(abs(slope))
    if magnitude <= 0 or not math.isfinite(1/magnitude):
        raise ValueError("トルク係数が不正")
    inverse = f32(expected_sign/magnitude)
    direction = 1 if slope > 0 else -1
    if direction != expected_sign:
        raise ValueError("電流方向と車輪エンコーダ方向が不一致")
    for group in (fit, check):
        for r in group:
            measured = r["wheel_torque_nm"]
            raw = r["command_raw"]
            if raw and measured*raw*direction <= 0:
                raise ValueError("正負のトルク符号不一致")
            r["predicted_nm"] = direction*magnitude*r["command_a"]
            r["error_nm"] = r["predicted_nm"]-measured
            if abs(r["error_nm"]) > tolerance:
                raise ValueError("比例モデル残差が許容値を超過")
    # 両測定群・両方向の共通測定包絡。安全上限ではなく観測範囲。
    extent = min(max(r["command_raw"] for r in group) for group in (fit, check))
    extent = min(extent, *(max(-r["command_raw"] for r in group) for group in (fit, check)))
    return dict(conversion=dict(wheelTorqueNmPerAmp=magnitude,currentDirection=direction,
                                maxAbsCurrentA=None,verified=False),
                inverse_float32=inverse,conditions=conditions.strip(),max_error_nm=tolerance,
                common_measured_abs_command_a=extent*20/16384,
                fit=fit,validation=check,
                fit_max_error_nm=max(abs(r["error_nm"]) for r in fit),
                validation_max_error_nm=max(abs(r["error_nm"]) for r in check))


def derive(report, measurements):
    report = candidate(report)
    if report.get("schema") != 1:
        raise ValueError("既存6軸校正レポートschema不一致")
    legs = candidate(report.get("leg_calibration"))["legs"]
    wheels = candidate(report.get("wheel_calibration"))["wheels"]
    if set(legs) != {"left", "right"} or set(wheels) != set(WHEELS):
        raise ValueError("左右校正候補が必要")
    if not isinstance(measurements, dict) or set(measurements) != set(WHEELS):
        raise ValueError("左右車輪のトルク測定を明示")
    rs = []
    for side in ("left", "right"):
        m = legs[side]
        if m.get("calibrated") is not False:
            raise ValueError("未認定の脚校正候補が必要")
        driving, driven = m["drivingTeeth"], m["drivenTeeth"]
        if any(type(n) is not int or n <= 0 for n in (driving, driven)):
            raise ValueError("正整数の実測歯数が必要")
        directions = m["direction"]
        if not isinstance(directions, list) or len(directions) != 2:
            raise ValueError("各脚2軸の方向が必要")
        ratio = f32(driven/driving)
        if ratio <= 0:
            raise ValueError("減速比がfloat32で表現できない")
        f32(1/ratio)
        for d in directions:
            rs.append(dict(motorRevsPerJointRev=ratio,motorDirection=sign(d),
                           maxAbsMotorTorqueNm=None,verified=False))
    fits = {}
    for name in WHEELS:
        odom = candidate(wheels[name]["odometry"])
        fits[name] = wheel_fit(measurements[name],sign(odom["direction"]))
    return dict(schema=1,verified=False,axis_order=["left_a","left_b","right_a","right_b",*WHEELS],
                MotorCommandConfig_candidate=dict(rs06=rs,c620=[fits[n]["conversion"] for n in WHEELS]),
                wheels=fits,
                note="RS06は既存仮想仕事の理想伝達比のみ。損失・出力軸トルクは未認定。"
                     "C620はワイヤ指令Aと実測車輪Nmの条件付き実効係数。フィードバック電流やDC入力電流は使わない。"
                     "測定包絡は安全上限ではない。全上限は未設定、verified=false。実機設定への自動反映なし。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration_report", type=Path)
    parser.add_argument("measurements", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        raw_report = args.calibration_report.read_bytes()
        raw_measured = args.measurements.read_bytes()
        report = derive(json.loads(raw_report),json.loads(raw_measured))
        report["input_sha256"] = dict(calibration_report=hashlib.sha256(raw_report).hexdigest(),
                                      measurements=hashlib.sha256(raw_measured).hexdigest())
        payload = json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+"\n"
        with args.output.open("x",encoding="utf-8") as target:
            target.write(payload)
    except (OSError,ValueError,TypeError,KeyError,AttributeError,ArithmeticError) as exc:
        parser.exit(1,f"トルク換算候補生成失敗: {exc}\n")
    print("PASS 6軸換算候補。実機の駆動認定ではない。")


if __name__ == "__main__":
    main()
