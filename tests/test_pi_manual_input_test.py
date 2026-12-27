#!/usr/bin/env python3
"""人工単調時計による試験入力の所有権・期限・異常入力の検証。ROSなし。"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))
from balancing_web.manual_input_test import ManualInputTest, PhysicalMotionLimits


class TestManualInput(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.input = ManualInputTest(lambda: self.now)

    def test_single_session_and_order(self):
        key = self.input.open()
        with self.assertRaises(ValueError):
            self.input.open()
        self.input.update(key, 1, .5, -.25)
        self.assertEqual(self.input.snapshot()["value"], {"forward": .5, "turn": -.25, "sequence": 1})
        for session, seq in ((key, 1), (key, 0), ("other", 2)):
            with self.assertRaises(ValueError):
                self.input.update(session, seq, 0, 0)
        self.assertEqual(self.input.snapshot()["value"]["sequence"], 1)

    def test_timeout_and_recovery(self):
        key = self.input.open()
        self.input.update(key, 1, 1, -1)
        self.now = .249
        self.assertTrue(self.input.snapshot()["active"])
        self.now = .25
        self.assertEqual(self.input.snapshot(), {"enabled": True, "active": False, "value": None})
        with self.assertRaises(ValueError):
            self.input.update(key, 2, 0, 0)
        new = self.input.open()
        self.assertNotEqual(key, new)
        self.assertIsNone(self.input.snapshot()["value"])
        with self.assertRaises(ValueError):
            self.input.release(key)

    def test_release_and_invalid_values(self):
        key = self.input.open()
        for seq, forward, turn in ((True, 0, 0), (1, True, 0), (1, 1.01, 0),
                                    (1, float("nan"), 0), (1, 0, float("inf")),
                                    (1, "0", 0), (2147483648, 0, 0)):
            with self.subTest(seq=seq, forward=forward, turn=turn), self.assertRaises(ValueError):
                self.input.update(key, seq, forward, turn)
        self.assertIsNone(self.input.snapshot()["value"])
        self.input.update(key, 1, 0, 0)
        self.input.release(key)
        self.assertFalse(self.input.snapshot()["active"])
        with self.assertRaises(ValueError):
            self.input.update(key, 2, 0, 0)

    def test_pending_only_once_latest_and_release(self):
        samples = []
        key = self.input.open()
        self.input.update(key, 1, .25, .5)
        self.input.update(key, 2, .5, -.25)
        self.input.publish_pending(lambda *v: samples.append(v))
        self.input.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(len(samples), 1)
        self.assertEqual(samples[0][1:], (.5, -.25))
        self.input.update(key, 3, 0, 0)
        self.now = .1
        self.input.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(len(samples), 1)
        self.input.update(key, 4, 1, 1)
        self.input.release(key)
        self.input.publish_pending(lambda *v: samples.append(v))
        self.input.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(len(samples), 2)
        self.assertEqual(samples[-1][1:], (0.0, 0.0))
        key = self.input.open()
        self.input.update(key, 1, .5, .5)
        self.now += .25
        self.input.publish_pending(lambda *v: samples.append(v))
        self.input.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(len(samples), 3)
        self.assertEqual(samples[-1][1:], (0.0, 0.0))

    def test_rejected_input_does_not_extend_deadline(self):
        key = self.input.open()
        self.now = .2
        with self.assertRaises(ValueError):
            self.input.update(key, 1, 2, 0)
        self.now = .25
        self.assertFalse(self.input.snapshot()["active"])


class TestPhysicalInput(unittest.TestCase):
    def test_explicit_limits_and_scaling(self):
        for args in ((0, 1, 100), (1, float("inf"), 100), (1, 1, 0),
                     (True, 1, 100), (1, 1, True), (1e40, 1, 100)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                PhysicalMotionLimits(*args)
        limits = PhysicalMotionLimits(.8, 1.6, 150)
        self.assertEqual(limits.scale(.5, -.25), (.4, -.4))

    def test_neutral_loss_stop_and_no_replay(self):
        clock = [0.]
        allowed = [True]
        samples = []
        session = PhysicalMotionLimits(.8, 1.6, 150).input_session(lambda: allowed[0], lambda: clock[0])
        key = session.open()
        with self.assertRaises(ValueError):
            session.update(key, 1, 1, 0)
        session.update(key, 1, 0, 0)
        session.update(key, 2, .5, -.25)
        session.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(samples[-1][1:], (.5, -.25))
        session.update(key, 3, .6, .3)
        allowed[0] = False
        session.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(samples[-1][1:], (0., 0.))
        self.assertFalse(session.snapshot()["active"])
        allowed[0] = True
        with self.assertRaises(ValueError):
            session.update(key, 4, .1, 0)
        new = session.open()
        session.update(new, 1, 0, 0)
        session.update(new, 2, .1, 0)
        session.cancel()
        session.publish_pending(lambda *v: samples.append(v))
        session.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(len(samples), 3)
        self.assertEqual(samples[-1][1:], (0., 0.))

    def test_approved_age_caps_session_and_pending(self):
        clock = [0.]
        samples = []
        session = PhysicalMotionLimits(.8, 1.6, 80).input_session(lambda: True, lambda: clock[0])
        key = session.open()
        session.update(key, 1, 0, 0)
        session.update(key, 2, .1, 0)
        clock[0] = .08
        session.publish_pending(lambda *v: samples.append(v))
        self.assertEqual(len(samples), 1)
        self.assertEqual(samples[-1][1:], (0., 0.))
        self.assertFalse(session.snapshot()["active"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
