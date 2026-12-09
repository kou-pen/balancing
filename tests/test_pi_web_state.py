#!/usr/bin/env python3
"""表示用キャッシュの期限境界を人工時計で検証。ROSなしでも動く。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))
from balancing_web.state import MonitorState, STATUS_FIELDS, OBSERVATION_FIELDS


class Clock:
    def __init__(self):
        self.wall = 1_800_000_000_000_000_000
        self.steady = 10_000_000_000

    def advance(self, us):
        self.wall += us * 1000
        self.steady += us * 1000


class TestMonitor(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.state = MonitorState(lambda: self.clock.wall, lambda: self.clock.steady)
        self.clock.advance(1000)

    def report(self, key="power", age=0, delay=0, fresh=True, has_sample=True, **extra):
        sec, ns = divmod(self.clock.wall - delay * 1000, 10**9)
        values = dict.fromkeys(STATUS_FIELDS.get(key, OBSERVATION_FIELDS.get(key, ())), 0)
        values.update(extra)
        return NS(stamp=NS(sec=sec, nanosec=ns), sample_age_us=age, fresh=fresh,
                  has_sample=has_sample, **values)

    def test_unknown_and_independent_samples(self):
        self.assertEqual(len(self.state.snapshot()), 10)
        self.assertTrue(all(s["quality"] == "unknown" and not s["values"] for s in self.state.snapshot().values()))
        self.state.update("power", self.report(has_sample=False))
        self.assertEqual(self.state.snapshot()["power"]["quality"], "unknown")
        self.clock.advance(1)
        self.state.update("power", self.report(state=2))
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 2)
        self.assertEqual(self.state.snapshot()["robot"]["quality"], "unknown")

    def test_status_age_and_stream_expiry(self):
        self.clock.advance(50_000)
        self.state.update("power", self.report(age=400_000, delay=50_000, state=2))
        self.assertEqual(self.state.snapshot()["power"]["remaining_ms"], 50)
        self.clock.advance(49_999)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "fresh")
        self.clock.advance(1)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 2)
        self.state.update("power", self.report(state=2))
        self.clock.advance(500_000)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 2)

    def test_configured_limits(self):
        self.state = MonitorState(lambda: self.clock.wall, lambda: self.clock.steady,
                                  status_limit_us=120_000, observation_limit_us=50_000)
        self.clock.advance(1000)
        self.state.update("power", self.report(state=2))
        self.state.update("attitude", self.report("attitude", pitch_rad=.25))
        self.clock.advance(50_000)
        self.assertEqual(self.state.snapshot()["attitude"]["quality"], "stale")
        self.assertEqual(self.state.snapshot()["power"]["remaining_ms"], 70)
        self.clock.advance(70_000)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")

    def test_invalid_and_old_status(self):
        self.state.update("power", self.report(state=2))
        self.state.update("power", self.report(state=0))
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 2)
        self.clock.advance(1)
        self.state.update("power", self.report(delay=-1, state=0))
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 2)
        self.state.update("power", self.report(fresh=False, state=0))
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")
        self.clock.advance(1)
        self.state.update("power", self.report(state=9))
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")

    def test_observation_finite_and_independent_expiry(self):
        self.state.update("attitude", self.report("attitude", age=249_999, pitch_rad=.25))
        self.assertEqual(self.state.snapshot()["attitude"]["quality"], "fresh")
        self.clock.advance(1)
        self.assertEqual(self.state.snapshot()["attitude"]["quality"], "stale")
        self.state.update("attitude", self.report("attitude", pitch_rad=float("nan")))
        self.assertEqual(self.state.snapshot()["attitude"]["values"], {})
        self.assertEqual(self.state.snapshot()["attitude"]["quality"], "stale")
        self.clock.advance(1)
        self.state.update("yaw_rate", self.report("yaw_rate", yaw_rad_s=-.25))
        self.assertEqual(self.state.snapshot()["yaw_rate"]["values"]["yaw_rad_s"], -.25)

    def test_clock_jump(self):
        self.state.update("power", self.report(state=2))
        old = self.report(state=2)
        self.clock.wall += 1_000_000_000
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 2)
        self.state.update("power", old)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")
        self.clock.advance(1)
        self.state.update("power", self.report(state=2))
        self.assertEqual(self.state.snapshot()["power"]["quality"], "fresh")

    def test_backward_jump_retains_stale_and_accepts_new_epoch(self):
        self.state.update("power", self.report(state=3, fault_bits=42))
        old = self.report(state=0)
        self.clock.wall -= 100_000_000_000
        stale = self.state.snapshot()["power"]
        self.assertEqual(stale["quality"], "stale")
        self.assertEqual(stale["values"]["fault_bits"], 42)
        self.state.update("power", old)
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 3)
        self.clock.advance(1000)
        self.state.update("power", self.report(state=0))
        self.assertEqual(self.state.snapshot()["power"]["quality"], "fresh")
        self.assertEqual(self.state.snapshot()["power"]["values"]["state"], 0)

    def test_unreceived_stays_unknown_past_stream_limit(self):
        self.state.update("power", self.report(has_sample=False))
        self.clock.advance(1_500_000)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "unknown")

    def test_stream_limit_scales_above_one_second(self):
        self.state = MonitorState(lambda: self.clock.wall, lambda: self.clock.steady,
                                  status_limit_us=2_000_000, observation_limit_us=1_500_000)
        self.clock.advance(1000)
        self.state.update("power", self.report(state=2))
        self.state.update("attitude", self.report("attitude", pitch_rad=.25))
        self.clock.advance(1_200_000)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "fresh")
        self.assertEqual(self.state.snapshot()["attitude"]["quality"], "fresh")
        self.clock.advance(300_000)
        self.assertEqual(self.state.snapshot()["attitude"]["quality"], "stale")
        self.assertEqual(self.state.snapshot()["power"]["quality"], "fresh")
        self.clock.advance(500_000)
        self.assertEqual(self.state.snapshot()["power"]["quality"], "stale")


if __name__ == "__main__":
    unittest.main(verbosity=2)
