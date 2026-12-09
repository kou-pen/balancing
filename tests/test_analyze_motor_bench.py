"""単軸CANログの受信データ解析。物理CANは使用しない。"""
import csv
import io
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from analyze_motor_bench import FIELDS, analyze, decode  # noqa: E402


class MotorBenchLogTests(unittest.TestCase):
    def test_c620_signed_raw_and_rotor_units(self):
        _, row = decode("(1.100000) can0 201#1000FFC0FF000A00", "can0", "c620", 1)
        self.assertAlmostEqual(row["angle_rad"], math.pi)
        self.assertEqual(row["velocity_raw"], -64)
        self.assertEqual(row["effort_raw"], -256)
        self.assertEqual(row["temperature_c"], 10)
        self.assertNotIn("effort_nm", row)

    def test_c620_filter_and_invalid(self):
        for line in (
            "(1.0) can1 201#0000000000000000",
            "(1.0) can0 202#0000000000000000",
            "(1.0) can0 00000201#0000000000000000",
            "(1.0) can0 201#2000000000000000",
            "(1.0) can0 201#00000000",
            "(1.0) can0 201#R8",
            "(1.0) can0 201##10000000000000000",
            "(1.0) can0 200#0000000000000000",
        ):
            with self.subTest(line=line):
                self.assertIsNone(decode(line, "can0", "c620", 1))

    def test_rs06_range_and_fields(self):
        line = "(1.0) can0 0285015A#FFFF00008000012C"
        _, row = decode(line, "can0", "rs06", 1, 0x5A)
        self.assertEqual(row["mode"], 2)
        self.assertEqual(row["fault_bits"], 5)
        self.assertEqual(row["report_type"], 2)
        self.assertAlmostEqual(row["angle_rad"], 4 * math.pi)
        self.assertEqual(row["temperature_c"], 30)
        self.assertNotIn("velocity_rad_s", row)
        self.assertEqual(decode(line, "can0", "rs06", 1, 0x5A, 15)[1]["velocity_rad_s"], -15)
        self.assertEqual(decode(line, "can0", "rs06", 1, 0x5A, 50)[1]["velocity_rad_s"], -50)

    def test_rs06_report_filter(self):
        self.assertEqual(decode("(1.0) can0 1800015A#0000000000000000", "can0", "rs06", 1, 0x5A)[1]["report_type"], 24)
        self.assertIsNone(decode("(1.0) can0 1800015A#0000000000000000", "can0", "rs06", 1, 0x5A, report_type=2))
        for id_text in ("18005A01", "0200015B", "02C0015A", "0100015A", "0200025A", "9800015A"):
            self.assertIsNone(decode(f"(1.0) can0 {id_text}#0000000000000000", "can0", "rs06", 1, 0x5A))

    def test_interval_precision_and_filtering(self):
        target = io.StringIO()
        count, intervals = analyze(
            ["(1790000000.000001) can0 201#0000000000000000",
             "(1790000000.000500) can0 202#0000000000000000",
             "(1790000000.001001) can0 201#0000000000000000",
             "(1790000000.003001) can0 201#0000000000000000"],
            csv.DictWriter(target, fieldnames=FIELDS),
            interface="can0", motor="c620", motor_id=1,
        )
        self.assertEqual(count, 3)
        self.assertEqual(intervals, [0.001, 0.002])
        rows = list(csv.DictReader(io.StringIO(target.getvalue())))
        self.assertEqual(rows[0]["interval_s"], "")
        self.assertEqual(rows[2]["elapsed_s"], "0.003000")

    def test_reverse_clock_is_error(self):
        with self.assertRaisesRegex(ValueError, "逆行"):
            analyze(
                ["(2.0) can0 201#0000000000000000", "(1.0) can0 201#0000000000000000"],
                csv.DictWriter(io.StringIO(), fieldnames=FIELDS),
                interface="can0", motor="c620", motor_id=1,
            )

    def test_empty_selection(self):
        self.assertEqual(analyze([], csv.DictWriter(io.StringIO(), fieldnames=FIELDS),
                                 interface="can0", motor="c620", motor_id=1), (0, []))


if __name__ == "__main__":
    unittest.main()
