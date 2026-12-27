"""ROSなしで6軸・別バス・鮮度・設定の境界を検証。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))
from balancing_web.six_axis_monitor import SixAxisSelection, SixAxisMonitorState


class SixAxisTest(unittest.TestCase):
    def setUp(self):
        self.now = 1_000_000_000
        self.selection = SixAxisSelection.from_strings("1,2,3,4", "0x5a", "15,,50,15")
        self.state = SixAxisMonitorState(self.selection, wall=lambda: self.now, steady=lambda: self.now)

    def frame(self, ident, extended=False, error=False):
        sec, ns = divmod(self.now, 10**9)
        return NS(id=ident, is_extended=extended, is_error=error, is_rtr=False, dlc=8,
                  data=bytes.fromhex("100000008000012C"), header=NS(stamp=NS(sec=sec, nanosec=ns)))

    def test_axes_and_filters(self):
        self.assertEqual(len(self.selection.filters(1).split(",")), 9)
        self.assertEqual(self.selection.filters(2), "201:DFFFFFFF,202:DFFFFFFF,#000001C5")
        self.assertEqual(self.selection.legs[1].speed_range, None)
        self.assertEqual(self.selection.legs[2].speed_range, 50)
        for args in (("1,1,3,4","90",""),("1,2,3","90",""),("1,2,3,4","1",""),
                     ("1,2,3,4","90","15"),("1,2,3,4","90","15,20,15,15")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                SixAxisSelection.from_strings(*args)

    def populate(self):
        self.now += 1_000_000
        for i in range(1, 5):
            self.state.update(1, self.frame(0x1800005A | (i << 8), True))
        for i in (1, 2):
            self.state.update(2, self.frame(0x200+i))

    def test_independent_axes_and_bus(self):
        self.populate()
        s = self.state.snapshot()
        self.assertEqual(s["fresh_count"], 6)
        self.assertEqual(s["axes"]["left_a"]["values"]["velocity_rad_s"], -15)
        self.assertNotIn("velocity_rad_s", s["axes"]["left_b"]["values"])
        self.now += 1_000_000
        self.state.update(2, self.frame(0x1800015A, True))
        self.state.update(1, self.frame(0x201))
        self.assertTrue(all(s["count"] == 1 for s in self.state.snapshot()["axes"].values()))

    def test_bus_error_and_partial_expiry(self):
        self.populate()
        self.now += 1_000_000
        self.state.update(1, self.frame(0, error=True))
        self.assertEqual(self.state.snapshot()["fresh_count"], 2)
        self.state.update(1, self.frame(0x1800015A, True))
        self.assertEqual(self.state.snapshot()["fresh_count"], 2)
        self.now += 249_000_000
        self.state.update(1, self.frame(0x1800015A, True))
        s = self.state.snapshot()
        self.assertEqual(s["fresh_count"], 1)
        self.assertEqual(s["axes"]["left_wheel"]["quality"], "stale")
        self.assertEqual(s["axes"]["left_wheel"]["values"], {})
        self.now -= 50_000_000
        self.assertEqual(self.state.snapshot()["fresh_count"], 0)


if __name__ == "__main__":
    unittest.main()
