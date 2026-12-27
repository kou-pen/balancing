#!/usr/bin/env python3
"""F303の投入診断記録(balancing_f303_traceのメモリダンプ)を表にする。読取りのみで実機操作なし。"""
import struct
import sys

SIZE = 128
WINDOW_OFFSET = SIZE * 8 + 12  # recent[8], faultWindow[8]
BATTERY_V, BUS_V, CURRENT_A = 0.01535, 0.01543, 0.0448
FLAGS = ("PRE", "MAIN", "FAULT", "DONE", "ESTOP_OK", "HW_FAULT", "STOP_PENDING", "LATE")
UNSAFE = ("TPS_FLT_T", "TPS_FLT_I", "ESTOP")


def names(value, table):
    return ",".join(n for i, n in enumerate(table) if value & (1 << i)) or "-"


def row(label, data, offset):
    battery, bus, current, flags, unsafe = struct.unpack_from("<HHHBB", data, offset)
    print(f"{label}  vbat={battery * BATTERY_V:6.2f} V  bus={bus * BUS_V:6.2f} V  "
          f"i={current * CURRENT_A:6.2f} A  {names(flags, FLAGS):40s} {names(unsafe, UNSAFE)}")


def main(path):
    data = open(path, "rb").read()
    if len(data) < SIZE * 8 + 10:
        sys.exit("dump is too short")
    next_, count, remaining, frozen, armed, main_seen = struct.unpack_from("<HHH???", data, SIZE * 8)
    print(f"count={count} frozen={frozen} armed={armed} main_seen={main_seen}")
    for i in range(count):
        row(f"{i - count + 1:5d} ms", data, ((next_ - count + i) % SIZE) * 8)
    if len(data) >= WINDOW_OFFSET + 8 * 16:
        print(f"fault transitions={data[WINDOW_OFFSET - 1]} (last one below)")
        for i in range(8):
            row(f"fault{i - 7:3d}", data, WINDOW_OFFSET + 64 + i * 8)


if __name__ == "__main__":
    main(sys.argv[1])
