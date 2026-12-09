"""単軸受信の鮮度・フィルタ・時計・無効化をROSなしで検査。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))
from balancing_web.bench_monitor import BenchMonitorState  # noqa: E402
from balancing_web.motor_feedback import BenchSelection  # noqa: E402


class BenchMonitorTests(unittest.TestCase):
    def setUp(self):
        self.wall = 1_000_000_000
        self.steady = 0
        self.state = BenchMonitorState(BenchSelection("c620", 1),
                                       lambda: self.wall, lambda: self.steady)

    def advance(self, ms):
        self.wall += ms * 1_000_000
        self.steady += ms * 1_000_000

    def frame(self, can_id=0x201, stamp=None, **kwargs):
        ns = self.wall if stamp is None else stamp
        sec, nanosec = divmod(ns, 10**9)
        return NS(**(dict(id=can_id, dlc=8, is_extended=False, is_rtr=False,
                          is_error=False, data=bytes.fromhex("1000FFC0FF000A00"),
                          header=NS(stamp=NS(sec=sec, nanosec=nanosec))) | kwargs))

    def test_fresh_expiry_and_intervals(self):
        self.assertEqual(self.state.snapshot()["quality"], "unknown")
        self.advance(1)
        self.state.update(self.frame())
        self.advance(2)
        self.state.update(self.frame())
        s = self.state.snapshot()
        self.assertEqual(s["quality"], "fresh")
        self.assertEqual(s["interval_ms"], 2)
        self.assertEqual(s["values"]["effort_raw"], -256)
        self.advance(250)
        self.assertEqual(self.state.snapshot()["quality"], "stale")
        self.assertEqual(self.state.snapshot()["values"], {})

    def test_invalid_and_old_frames_do_not_refresh(self):
        self.advance(1)
        self.state.update(self.frame())
        ns = self.wall
        self.advance(1)
        for f in (self.frame(0x202), self.frame(is_extended=True), self.frame(is_rtr=True),
                  self.frame(dlc=7), self.frame(stamp=ns), self.frame(stamp=self.wall+1)):
            self.state.update(f)
        self.assertEqual(self.state.snapshot()["count"], 1)

    def test_error_and_clock_boundary(self):
        self.advance(1)
        self.state.update(self.frame())
        self.state.update(self.frame(is_error=True))
        self.state.update(self.frame())
        self.assertEqual(self.state.snapshot()["quality"], "unknown")
        self.advance(1)
        self.state.update(self.frame())
        self.assertEqual(self.state.snapshot()["quality"], "fresh")
        self.wall -= 50_000_000
        self.assertEqual(self.state.snapshot()["quality"], "unknown")

    def test_selection_and_filters(self):
        self.assertIsNone(BenchSelection.from_strings("off", ""))
        self.assertEqual(BenchSelection("c620", 2).filters(), "202:DFFFFFFF,#000001C5")
        s = BenchSelection.from_strings("rs06", "1", "0x5a", "15", "24")
        self.assertEqual(s.filters(), "1800015A:DF00FFFF,#000001C5")
        for args in (("off","1"), ("c620","5"), ("rs06","1"), ("rs06","1","1"),
                     ("rs06","1","2","20"), ("c620","1","2")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                BenchSelection.from_strings(*args)

    def test_rs06_explicit_range_and_report(self):
        self.state = BenchMonitorState(BenchSelection("rs06", 1, 0x5A, 15, 24),
                                       lambda: self.wall, lambda: self.steady)
        self.advance(1)
        self.state.update(self.frame(0x0280015A, is_extended=True))
        self.assertEqual(self.state.snapshot()["quality"], "unknown")
        self.state.update(self.frame(0x1880015A, is_extended=True, data=bytes.fromhex("FFFF00008000012C")))
        self.assertEqual(self.state.snapshot()["values"]["velocity_rad_s"], -15)


if __name__ == "__main__":
    unittest.main()
