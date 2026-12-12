#!/usr/bin/env python3
"""6軸の candump -L 記録と実測機構角から校正候補を作る（読取り専用）。"""
from __future__ import annotations

import argparse
import csv
from decimal import Decimal, InvalidOperation
import json
import math
from pathlib import Path
import statistics
import heapq
import re
from dataclasses import dataclass

from analyze_motor_bench import FIELDS, decode
from balancing_web.motor_feedback import BenchSelection

LEGS = ("left_a", "left_b", "right_a", "right_b")
WHEELS = ("left_wheel", "right_wheel")
AXES = LEGS + WHEELS


def number(value, name, positive=False):
    if type(value) not in (float, int) or not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f"{name}: 有限な数値が必要")
    return float(value)


def stamp(value):
    # 大きなUNIX時刻をfloatに変換して近接観測の精度を落とさない。
    if not isinstance(value, str):
        raise ValueError("時刻は candump と同じ秒単位の文字列")
    try:
        t = Decimal(value)
    except InvalidOperation as exc:
        raise ValueError("時刻形式不正") from exc
    if not t.is_finite() or t < 0:
        raise ValueError("時刻不正")
    return t


@dataclass(frozen=True)
class Axis:
    name: str
    interface: str
    select: BenchSelection

    def matches(self, device, can_id, extended):
        # IDが一致したのに復号不能なフレームは無関係なフレームと区別する。
        s = self.select
        return device == self.interface and (
            (not extended and can_id == 0x200 + s.motor_id) if s.motor == "c620"
            else (extended and can_id >> 24 in (2, 24)
                  and (can_id >> 8) & 255 == s.motor_id and can_id & 255 == s.host_id
                  and (s.report_type is None or can_id >> 24 == s.report_type)))

    def decode(self, line):
        s = self.select
        return decode(line, self.interface, s.motor, s.motor_id,
                      s.host_id, s.speed_range, s.report_type)


def parse_axes(config):
    raw = config["axes"]
    if set(raw) != set(AXES):
        raise ValueError("左右脚A/B・左右車輪の6軸を明示する")
    axes = []
    identities = set()
    for name in AXES:
        a = raw[name]
        bus = a["interface"]
        if not isinstance(bus, str) or not bus or any(c.isspace() for c in bus):
            raise ValueError("interface不正")
        motor = "rs06" if name in LEGS else "c620"
        for key in ("motor_id", "host_id", "report_type"):
            if key in a and a[key] is not None and type(a[key]) is not int:
                raise ValueError(f"{name}: {key} は整数")
        sel = BenchSelection(motor, a["motor_id"], a.get("host_id"),
                             a.get("speed_range"), a.get("report_type"))
        identity = (bus, motor, sel.motor_id)
        if identity in identities:
            raise ValueError("同一バスのモータIDを複数軸へ割当不可")
        identities.add(identity)
        axes.append(Axis(name, bus, sel))
    # F446と同じ構成。左右脚は同じCAN1/ホスト、車輪はCAN2。
    legs, wheels = axes[:4], axes[4:]
    if (len({a.interface for a in legs}) != 1 or len({a.select.host_id for a in legs}) != 1
            or len({a.interface for a in wheels}) != 1 or legs[0].interface == wheels[0].interface
            or tuple(a.select.motor_id for a in wheels) != (1, 2)):
        raise ValueError("通常F446のCAN1/2構成（RS06共通host、C620 左ID1/右ID2）が必要")
    if legs[0].select.host_id in {a.select.motor_id for a in legs}:
        raise ValueError("RS06 host IDとモータIDの衝突")
    return axes


# 正規のIDに対する破損DLC等を検出するため、既存の厳密な8バイト
# パーサより先にIDのみを読む。FD/RTRも対象IDならエラーとする。
PREFIX = re.compile(r"^\((\d+(?:\.\d+)?)\)\s+(\S+)\s+([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})#")


def collect(lines, axes):
    samples = {a.name: [] for a in axes}
    origin = previous = None
    for line in lines:
        prefix = PREFIX.match(line.strip())
        if not prefix:
            continue
        t, device, identifier = prefix.groups()
        t = stamp(t)
        ident = int(identifier, 16)
        targets = [a for a in axes if a.matches(device, ident, len(identifier) == 8)]
        if not targets:
            continue
        if previous is not None and t < previous:
            raise ValueError("対象6軸の記録時刻が逆行")
        previous = t
        if origin is None:
            origin = t
        axis = targets[0]
        parsed = axis.decode(line)
        if parsed is None:
            raise ValueError(f"{axis.name}: 対象IDの不正フレーム @ {t}")
        _, row = parsed
        row["elapsed_s"] = t - origin
        entries = samples[axis.name]
        if entries:
            row["interval_s"] = t - entries[-1][0]
        entries.append((t, row))
    if origin is None:
        raise ValueError("対象フレームなし")
    return samples, origin


def interval_stats(entries):
    times = [t for t, _ in entries]
    intervals = [float(b-a) for a, b in zip(times, times[1:])]
    return {"count": len(times), "first_timestamp_s": str(times[0]) if times else None,
            "last_timestamp_s": str(times[-1]) if times else None,
            "min_interval_s": min(intervals) if intervals else None,
            "mean_interval_s": statistics.fmean(intervals) if intervals else None,
            "max_interval_s": max(intervals) if intervals else None}


def summarize(samples):
    result = {}
    for axis, entries in samples.items():
        result[axis] = interval_stats(entries)
        if axis in LEGS:
            result[axis]["report_types"] = {
                str(k): interval_stats([(t, r) for t, r in entries if r["report_type"] == k])
                for k in (2, 24)}
        result[axis]["fault_reports"] = sum(bool(r.get("fault_bits", 0)) for _, r in entries)
    return result


def static_sample(entries, start, end, *, max_gap, min_samples, max_speed, max_span):
    # 外部治具で静止した既知姿勢の時間窓。ログだけでは静止を証明できない。
    values = [(t, r) for t, r in entries if start <= t <= end]
    if len(values) < min_samples:
        raise ValueError("静止窓のサンプル不足")
    if any(b[0] <= a[0] for a, b in zip(values, values[1:])):
        raise ValueError("静止窓内の軸別時刻が重複")
    times = [start, *(t for t, _ in values), end]
    if max(b-a for a, b in zip(times, times[1:])) > max_gap:
        raise ValueError("静止窓の観測間隔超過")
    rows = [r for _, r in values]
    if any(r.get("fault_bits") or r.get("mode") != 0 or "velocity_rad_s" not in r
           or abs(r["velocity_rad_s"]) > max_speed for r in rows):
        raise ValueError("Reset/無故障/速度レンジ/静止速度の条件不成立")
    angles = [r["angle_rad"] for r in rows]
    # 生角の折返しや多回転を補完せず、窓内変化が大きければ拒否。
    if max(angles)-min(angles) > max_span:
        raise ValueError("静止窓の角度変動超過")
    return {"motor_angle_rad": statistics.fmean(angles), "count": len(rows),
            "span_rad": max(angles)-min(angles), "first_timestamp_s": str(values[0][0]),
            "last_timestamp_s": str(values[-1][0])}


def calibration(samples, config):
    spec = config.get("leg_calibration")
    if spec is None:
        return None
    gap = Decimal(str(number(spec["max_gap_s"], "max_gap_s", True)))
    min_samples = spec["min_samples"]
    if type(min_samples) is not int or min_samples < 3:
        raise ValueError("min_samplesは3以上")
    speed = number(spec["max_speed_rad_s"], "max_speed_rad_s", True)
    span = number(spec["max_angle_span_rad"], "max_angle_span_rad", True)
    residual = number(spec["max_joint_error_rad"], "max_joint_error_rad", True)
    travel = number(spec["min_joint_travel_rad"], "min_joint_travel_rad", True)
    if travel <= 2*residual:
        raise ValueError("符号識別のため最小移動角は許容誤差の2倍超")
    poses = spec["poses"]
    if len(poses) < 3:
        raise ValueError("既知姿勢は3点以上")
    windows = []
    last_end = None
    for pose in poses:
        start, end = stamp(pose["start_s"]), stamp(pose["end_s"])
        if start >= end or (last_end is not None and start <= last_end):
            raise ValueError("姿勢窓の順序または重複不正")
        last_end = end
        evidence = pose["evidence"]
        if not isinstance(evidence, str) or not evidence.strip():
            raise ValueError("外部測定証跡を明記する")
        refs = pose["joint_rad"]
        if set(refs) != set(LEGS):
            raise ValueError("姿勢ごとに実測4関節角を明示する")
        windows.append({"start_s": str(start), "end_s": str(end), "evidence": evidence,
                        "joint_rad": {a: number(refs[a], a) for a in LEGS},
                        "observations": {a: static_sample(samples[a], start, end, max_gap=gap,
                            min_samples=min_samples, max_speed=speed, max_span=span) for a in LEGS}})
    output = {}
    for side, names in (("left", LEGS[:2]), ("right", LEGS[2:])):
        teeth = spec["teeth"][side]
        driving, driven = (teeth[k] for k in ("driving", "driven"))
        if any(type(v) is not int or v <= 0 for v in (driving, driven)):
            raise ValueError("歯数は実測の正整数")
        scale = driving/driven
        result = {"drivingTeeth": driving, "drivenTeeth": driven, "motorZeroRad": [],
                  "jointOffsetRad": [], "direction": [], "calibrated": False,
                  "max_error_rad": [], "errors_rad": []}
        for axis in names:
            m = [w["observations"][axis]["motor_angle_rad"] for w in windows]
            q = [w["joint_rad"][axis] for w in windows]
            if max(q)-min(q) < travel:
                raise ValueError(f"{axis}: 実測関節の移動量不足")
            # LegMotorTransformと同じ式。第1姿勢を原点基準にし、
            # 既知の歯数比を固定、両符号を照合する。比を都合よく再フィットしない。
            errors = {s: [q[0]+s*scale*(v-m[0])-target for v, target in zip(m, q)]
                      for s in (-1, 1)}
            valid = [s for s, e in errors.items() if max(map(abs, e)) <= residual]
            if len(valid) != 1:
                raise ValueError(f"{axis}: 符号/比/原点を一意に照合できない")
            s = valid[0]
            result["motorZeroRad"].append(m[0])
            result["jointOffsetRad"].append(q[0])
            result["direction"].append(s)
            result["max_error_rad"].append(max(map(abs, errors[s])))
            result["errors_rad"].append(errors[s])
        output[side] = result
    return {"legs": output, "poses": windows, "verified": False,
            "note": "候補のみ。再起動照合・実機安全認定・駆動許可は別。折返し補正なし。"}


def analyze(lines, config):
    axes = parse_axes(config)
    samples, origin = collect(lines, axes)
    stats = summarize(samples)
    missing = [a for a in AXES if not stats[a]["count"]]
    if missing:
        raise ValueError("未観測軸: " + ", ".join(missing))
    # 校正ではType2/24の片方を除外すると故障報告を隠すおそれがある。
    if config.get("leg_calibration") is not None and any(a.select.report_type is not None for a in axes[:4]):
        raise ValueError("校正ではType2/24を両方収録する（report_type指定不可）")
    candidate = calibration(samples, config)
    report = {"schema": 1, "verified": False, "origin_timestamp_s": str(origin),
              "mapping": config["axes"], "statistics": stats, "leg_calibration": candidate,
              "note": "受信時刻であり同時サンプリング・物理停止・CAN送信完了の証明ではない。車輪角はロータ単回転。"}
    return report, samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="新規出力ディレクトリ")
    args = parser.parse_args()
    try:
        config = json.loads(args.config.read_text(encoding="utf-8"))
        with args.input.open(encoding="utf-8") as source:
            report, samples = analyze(source, config)
        # 入力検証が完了するまで出力先を作らない。既存ログは上書きしない。
        args.output.mkdir()
        with (args.output/"report.json").open("x", encoding="utf-8") as target:
            json.dump(report, target, ensure_ascii=False, indent=2, allow_nan=False)
            target.write("\n")
        with (args.output/"six_axes.csv").open("x", encoding="utf-8", newline="") as target:
            writer = csv.DictWriter(target, fieldnames=("axis", "timestamp_s", *FIELDS))
            writer.writeheader()
            # 共通時刻基準で並べ替え、軸別の受信間隔も保持。
            def tagged(axis, entries):
                for t, row in entries:
                    yield t, axis, row
            merged = heapq.merge(*(tagged(axis, entries) for axis, entries in samples.items()),
                                 key=lambda x: (x[0], x[1]))
            for t, axis, row in merged:
                writer.writerow({"axis": axis, "timestamp_s": t, **row})
    except (OSError, ValueError, TypeError, KeyError, AttributeError, OverflowError) as exc:
        parser.exit(1, f"6軸記録解析失敗: {exc}\n")
    print("PASS 6軸受信ログ解析。実機認定・駆動許可ではない。")


if __name__ == "__main__":
    main()