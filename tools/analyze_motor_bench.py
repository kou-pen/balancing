#!/usr/bin/env python3
"""単軸試験の candump -L 記録をCSV化する。CAN接続・送信は行わない。"""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import sys
from decimal import Decimal
from pathlib import Path

# Webと同じデコードをROSなしのリポジトリ直実行でも使用する。
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))
from balancing_web.motor_feedback import decode_feedback  # noqa: E402

# candump -L のClassic CANデータフレームのみ。FD/RTR/エラーフレームは対象外。
LINE = re.compile(r"^\((\d+(?:\.\d+)?)\)\s+(\S+)\s+([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})#([0-9A-Fa-f]{16})$")
FIELDS = (
    "elapsed_s", "interval_s", "interface", "can_id", "data_hex",
    "motor_id", "host_id", "report_type", "mode", "fault_bits",
    "angle_raw", "velocity_raw", "effort_raw", "temperature_raw",
    "angle_rad", "velocity_rad_s", "effort_nm", "temperature_c",
)


def decode(line: str, interface: str, motor: str, motor_id: int,
           host_id: int | None = None, rs06_speed_range: float | None = None,
           report_type: int | None = None):
    """仕様の単位へ変換。未確認のRS06速度レンジ・C620電流換算は空欄にする。"""
    match = LINE.fullmatch(line.strip())
    if not match:
        return None
    stamp, device, id_text, data_text = match.groups()
    if device != interface:
        return None
    row = decode_feedback(int(id_text, 16), len(id_text) == 8, bytes.fromhex(data_text),
                          motor, motor_id, host_id, rs06_speed_range, report_type)
    if row is None:
        return None
    row["interface"] = device
    return Decimal(stamp), row


def analyze(lines, writer, **selection):
    """受信時刻の差を計算。時計逆行を黙って補正しない。"""
    writer.writeheader()
    first = previous = None
    count = 0
    intervals = []
    for line in lines:
        sample = decode(line, **selection)
        if sample is None:
            continue
        stamp, row = sample
        if first is None:
            first = stamp
        row["elapsed_s"] = stamp - first
        if previous is not None:
            delta = stamp - previous
            if delta < 0:
                raise ValueError("対象フレームの記録時刻が逆行しています")
            intervals.append(float(delta))
            row["interval_s"] = delta
        writer.writerow(row)
        previous = stamp
        count += 1
    return count, intervals


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--interface", required=True)
    parser.add_argument("--motor", choices=("rs06", "c620"), required=True)
    parser.add_argument("--motor-id", type=int, required=True)
    parser.add_argument("--host-id", type=lambda s: int(s, 0))
    parser.add_argument("--rs06-speed-range", type=float, choices=(15.0, 50.0))
    parser.add_argument("--report-type", type=int, choices=(2, 24))
    args = parser.parse_args()
    if args.motor == "rs06":
        if not (1 <= args.motor_id <= 255 and args.host_id is not None
                and 0 <= args.host_id <= 255 and args.host_id != args.motor_id):
            parser.error("RS06は異なる有効なmotor-id/host-idを明示する")
    elif (not (1 <= args.motor_id <= 4) or args.host_id is not None
          or args.rs06_speed_range is not None or args.report_type is not None):
        parser.error("C620はmotor-id 1..4のみ指定する")
    try:
        with args.input.open(encoding="utf-8") as source, args.output.open("x", encoding="utf-8", newline="") as target:
            count, intervals = analyze(
                source, csv.DictWriter(target, fieldnames=FIELDS),
                interface=args.interface, motor=args.motor, motor_id=args.motor_id,
                host_id=args.host_id, rs06_speed_range=args.rs06_speed_range, report_type=args.report_type,
            )
    except (OSError, ValueError) as exc:
        parser.exit(1, f"記録解析失敗: {exc}\n")
    if not count:
        parser.exit(1, "対象フレームなし（CSVはヘッダーのみ）\n")
    print(f"対象フレーム: {count}")
    if args.motor == "rs06" and args.report_type is None:
        print("Type2/24混合集計。定期報告周期の確認は --report-type 24 で分離する。")
    if intervals:
        mean = statistics.fmean(intervals)
        print(f"受信間隔 ms: min={min(intervals)*1000:.3f}, mean={mean*1000:.3f}, max={max(intervals)*1000:.3f}")
        if mean > 0:
            print(f"平均受信頻度 Hz: {1/mean:.3f}")
    print("受信ログの集計のみ。物理停止・送信完了・モータ安全性を保証しない。")


if __name__ == "__main__":
    main()
