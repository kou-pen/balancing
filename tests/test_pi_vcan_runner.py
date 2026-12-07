#!/usr/bin/env python3
"""systemdを起動せず、通常ユーザー側の要求・結果受渡しだけを検証する。"""
import os
import shutil
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipIf(os.geteuid() == 0, "requires ordinary user")
class VcanRunnerTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        for name in ("tools/request_pi_vcan_test.sh", "tools/pi_vcan_runner/job.sh"):
            target = root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
        self.request = root / "tools/request_pi_vcan_test.sh"
        self.job = root / "tools/pi_vcan_runner/job.sh"
        self.directory = root / "build/pi-vcan-runner"
        self.directory.mkdir(parents=True)

    def run_job(self, *args):
        subprocess.run(["bash", str(self.job), *args], check=True, timeout=5)

    def test_not_installed(self):
        result = subprocess.run(["bash", str(self.request)], capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 2)
        self.assertFalse((self.directory / "request").exists())

    def test_success_and_failure(self):
        (self.directory / "status").write_text("idle\n")
        for result, code, log, expected in (
            ("success", "0", "VCAN integration PASS\n", 0),
            ("success", "0", "incomplete\n", 1),
            ("exit-code", "1", "VCAN integration PASS\n", 1),
        ):
            with subprocess.Popen(["bash", str(self.request)], stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE) as worker:
                try:
                    deadline = time.monotonic() + 5
                    while not (self.directory / "request").exists():
                        self.assertLess(time.monotonic(), deadline)
                        time.sleep(.02)
                    self.assertEqual((self.directory / "status").read_text().strip(), "queued")
                    other = subprocess.run(["bash", str(self.request)], capture_output=True, timeout=5)
                    self.assertEqual(other.returncode, 2)
                    self.run_job("begin")
                    self.assertFalse((self.directory / "request").exists())
                    self.assertEqual((self.directory / "status").read_text().strip(), "running")
                    (self.directory / "latest.log").write_text(log)
                    self.run_job("finish", result, code)
                    worker.communicate(timeout=5)
                    self.assertEqual(worker.returncode, expected)
                finally:
                    if worker.poll() is None:
                        worker.kill()
                        worker.communicate()


if __name__ == "__main__":
    unittest.main(verbosity=2)
