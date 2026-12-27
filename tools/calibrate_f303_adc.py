#!/usr/bin/env python3
"""F303の3チャネルADCの校正候補を、独立した計器測定から作る。オフライン専用。"""
import argparse
import json
import math
from pathlib import Path
import statistics
import struct

CHANNELS = ("battery", "driveBus", "current")


def finite(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name}: 有限な数値が必要")
    return float(value)


def count(value):
    # CubeMXの12bit右詰めADC。uint16_tの全域を測定範囲と誤解しない。
    if type(value) is not int or not 0 <= value <= 4095:
        raise ValueError("ADC countは0..4095の整数")
    return value


def evidence(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("計器測定の証跡が必要")
    return value.strip()


def f32(value):
    result = struct.unpack("<f", struct.pack("<f", value))[0]
    if not math.isfinite(result):
        raise ValueError("float32の表現範囲外")
    return result


def predict(raw, scale, offset):
    # PowerMonitor.cppのfloat乗算・加算を個別に丸める。
    # 実機のコンパイラ最適化・ADCノイズを再現するものではない。
    return f32(f32(raw * scale) + offset)


def parse_samples(samples, voltage):
    if not isinstance(samples, list) or len(samples) < 3:
        raise ValueError("各測定群は3点以上")
    rows = []
    for s in samples:
        if not isinstance(s, dict) or set(s) != {"count", "reference", "evidence"}:
            raise ValueError("測定点はcount/reference/evidenceを明示")
        raw = count(s["count"])
        ref = finite(s["reference"], "reference")
        if voltage and ref < 0:
            raise ValueError("電圧の計器値は非負")
        rows.append({"count": raw, "reference": ref, "evidence": evidence(s["evidence"])})
    if len({s["count"] for s in rows}) < 3:
        raise ValueError("異なるADC countが3点以上必要")
    return rows


def calibrate_channel(name, config):
    if not isinstance(config, dict) or set(config) != {
            "minCount", "maxCount", "max_abs_error", "fit", "validation"}:
        raise ValueError(f"{name}: 校正範囲・許容誤差・2測定群を明示")
    lo, hi = count(config["minCount"]), count(config["maxCount"])
    tol = finite(config["max_abs_error"], "max_abs_error")
    if lo >= hi or tol <= 0:
        raise ValueError(f"{name}: 範囲または許容誤差不正")
    voltage = name != "current"
    fit = parse_samples(config["fit"], voltage)
    validation = parse_samples(config["validation"], voltage)
    # 異なる測定記録を要求する。同一計器の系統誤差や実際の独立性は別確認。
    if {s["evidence"] for s in fit} & {s["evidence"] for s in validation}:
        raise ValueError(f"{name}: fitとvalidationの証跡が重複")
    for rows in (fit, validation):
        if min(s["count"] for s in rows) > lo or max(s["count"] for s in rows) < hi:
            raise ValueError(f"{name}: 指定範囲が測定群の外側（外挿不可）")
    xbar = statistics.fmean(s["count"] for s in fit)
    ybar = statistics.fmean(s["reference"] for s in fit)
    denom = math.fsum((s["count"]-xbar)**2 for s in fit)
    slope = math.fsum((s["count"]-xbar)*(s["reference"]-ybar) for s in fit)/denom
    scale, offset = f32(slope), f32(ybar-slope*xbar)
    if scale == 0 or (voltage and scale < 0):
        raise ValueError(f"{name}: ADC変換係数の符号または大きさ不正")
    for raw in (lo, hi):
        predict(raw, scale, offset)
    # 採用されるfloat32の係数で評価する。検証データは再フィットに使わない。
    def residuals(rows):
        results = []
        for s in rows:
            value = predict(s["count"], scale, offset)
            error = value-s["reference"]
            if not math.isfinite(error) or abs(error) > tol:
                raise ValueError(f"{name}: 許容誤差超過 ({s['evidence']})")
            results.append({**s, "predicted": value, "error": error})
        return results
    f, v = residuals(fit), residuals(validation)
    return {"unit": "V" if voltage else "A",
            "AdcCalibration": {"minCount": lo, "maxCount": hi, "scale": scale, "offset": offset},
            "max_abs_error": tol, "fit": f, "validation": v,
            "fit_max_abs_error": max(abs(s["error"]) for s in f),
            "validation_max_abs_error": max(abs(s["error"]) for s in v),
            "verified": False}


def calibrate(config):
    if not isinstance(config, dict) or set(config) != set(CHANNELS):
        raise ValueError("battery/driveBus/currentの3チャネルを明示")
    channels = {name: calibrate_channel(name, config[name]) for name in CHANNELS}
    return {"schema": 1, "verified": False, "channels": channels,
            "PowerMonitorConfig_candidate": {"verified": False, **{
                name: channels[name]["AdcCalibration"] for name in CHANNELS}},
            "note": "校正候補のみ。保護閾値、観測期限、ゼロ点許容幅、実機採用は別。"
                    "測定の独立性・計器精度・温度・電源条件・再現性の証明ではない。"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    try:
        config = json.loads(args.input.read_text(encoding="utf-8"))
        report = calibrate(config)
        # 全入力の検証が成功してから書く。既存レポートを上書きしない。
        payload = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+"\n"
        with args.output.open("x", encoding="utf-8") as target:
            target.write(payload)
    except (ValueError, TypeError, OverflowError, OSError, ArithmeticError) as exc:
        parser.exit(1, f"ADC校正失敗: {exc}\n")
    print("PASS 3チャネル校正候補。実機認定・通電許可ではない。")


if __name__ == "__main__":
    main()
