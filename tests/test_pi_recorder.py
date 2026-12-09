#!/usr/bin/env python3
"""記録管理の入力・容量・プロセス異常。実ディスクを埋めず人工freeで検証。"""
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raspberry_pi/src/balancing_web"))
from balancing_web.recorder import Recorder, MIN_FREE_BYTES


class TestRecorder(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name) / "bags"
        self.free = MIN_FREE_BYTES * 2
        self.calls = []

        def spawn(args, **kwargs):
            self.calls.append((args, kwargs))
            raise OSError("artificial spawn failure")

        self.recorder = Recorder(self.root, free=lambda: self.free, spawn=spawn)
        self.addCleanup(self.directory.cleanup)
        self.addCleanup(self.recorder.close)

    def graph(self):
        self.recorder.update_graph({"/valid": ["std_msgs/msg/String"],
                                    "/_hidden": ["std_msgs/msg/String"],
                                    "/ambiguous": ["a", "b"]})

    def until_error(self):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            status = self.recorder.snapshot()
            if status["phase"] == "error":
                return status
            time.sleep(.01)
        self.fail("recorder did not reach error")

    def test_graph_and_input(self):
        with self.assertRaises(ValueError):
            self.recorder.start("selected", ["/valid"])
        self.graph()
        self.assertEqual(list(self.recorder.snapshot()["available"]), ["/valid"])
        for mode, topics in (("selected", []), ("selected", ["--output"]),
                             ("selected", ["/_hidden"]), ("selected", ["/valid", "/valid"]),
                             ("selected", [123]), ("all", ["/valid"]), ("bogus", [])):
            with self.subTest(mode=mode, topics=topics), self.assertRaises(ValueError):
                self.recorder.start(mode, topics)
        self.assertFalse(self.root.exists())
        self.assertEqual(self.calls, [])

    def test_low_space(self):
        self.graph()
        self.free = MIN_FREE_BYTES - 1
        self.recorder.start("selected", ["/valid"])
        self.assertIn("insufficient free space", self.until_error()["detail"])
        self.assertEqual(self.calls, [])

    def test_low_space_while_running(self):
        # 人工容量値を記録開始後に落とす。実ストレージを満杯にしない。
        self.recorder.close()
        children = []

        def spawn(args, **kwargs):
            child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"],
                                     **kwargs)
            children.append(child)
            return child

        self.recorder = Recorder(self.root, free=lambda: self.free, spawn=spawn)
        self.addCleanup(self.recorder.close)
        self.graph()
        self.recorder.start("selected", ["/valid"])
        deadline = time.monotonic() + 3
        while self.recorder.snapshot()["phase"] != "running":
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.01)
        self.free = MIN_FREE_BYTES - 1
        result = self.until_error()
        self.assertIn("insufficient free space", result["detail"])
        self.assertEqual(len(children), 1)
        self.assertIsNotNone(children[0].poll())

    def test_fixed_command_and_failure(self):
        self.graph()
        self.recorder.start("selected", ["/valid"])
        result = self.until_error()
        self.assertIn("artificial spawn failure", result["detail"])
        args, kwargs = self.calls[0]
        self.assertEqual(args[:3], ["ros2", "bag", "record"])
        self.assertEqual(args[-2:], ["--topics", "/valid"])
        self.assertIn(str(Path(result["path"])), args)
        self.assertNotIn("shell", kwargs)
        self.assertTrue(kwargs["start_new_session"])
        self.assertEqual(Path(result["path"]).parent, self.root)
        self.recorder.start("all", [])
        result2 = self.until_error()
        self.assertNotEqual(result["path"], result2["path"])
        self.assertEqual(self.calls[1][0][-1], "--all-topics")
        self.assertEqual(list(self.root.glob("*.log")), [])

    def test_stop_during_spawn(self):
        self.recorder.close()
        entered, release = threading.Event(), threading.Event()
        children = []
        def spawn(args, **kwargs):
            entered.set()
            if not release.wait(3):
                raise OSError("test timeout")
            child=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"],**kwargs)
            children.append(child)
            return child
        self.recorder=Recorder(self.root, free=lambda:self.free,spawn=spawn)
        self.addCleanup(self.recorder.close)
        self.addCleanup(release.set)
        self.graph()
        self.recorder.start("selected",["/valid"])
        self.assertTrue(entered.wait(1))
        self.recorder.stop()
        self.assertEqual(self.recorder.snapshot()["phase"],"stopping")
        with self.assertRaises(ValueError):
            self.recorder.start("selected",["/valid"])
        release.set()
        self.recorder.close()
        self.assertEqual(len(children),1)
        self.assertIsNotNone(children[0].poll())

    def test_stop_during_blocked_capacity_check(self):
        self.recorder.close()
        entered, release = threading.Event(), threading.Event()
        def slow_free():
            entered.set()
            if not release.wait(3):
                raise OSError("test timeout")
            return MIN_FREE_BYTES*2
        self.recorder=Recorder(self.root, free=slow_free,
                               spawn=lambda *a, **kw: self.fail("cancelled launch spawned"))
        self.addCleanup(self.recorder.close)
        self.addCleanup(release.set)
        self.graph()
        self.recorder.start("selected", ["/valid"])
        self.assertTrue(entered.wait(1))
        start=time.monotonic()
        self.assertEqual(self.recorder.snapshot()["phase"], "starting")
        self.recorder.stop()
        self.assertLess(time.monotonic()-start,.5)
        release.set()
        deadline=time.monotonic()+2
        while self.recorder.snapshot()["phase"]!="idle":
            self.assertLess(time.monotonic(), deadline)
            time.sleep(.01)

    def test_unexpected_launch_exception_resets_launching_and_closes(self):
        self.recorder.close()
        self.recorder = Recorder(self.root, free=lambda: self.free,
                                 spawn=lambda *a, **kw: (_ for _ in ()).throw(RuntimeError("boom")))
        self.addCleanup(self.recorder.close)
        self.graph()
        self.recorder.start("selected", ["/valid"])
        result = self.until_error()
        self.assertIn("boom", result["detail"])
        self.recorder.close(timeout=8)


if __name__ == "__main__":
    unittest.main(verbosity=2)
