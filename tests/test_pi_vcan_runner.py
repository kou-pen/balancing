#!/usr/bin/env python3
"""systemdを起動せず、通常ユーザー側の要求・結果受渡しだけを検証する。"""
import fcntl
import os
import sys
import shutil
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from stage_pi_vcan_target import stage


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
        self.root = root
        (root / ".gitignore").write_text("/build/\n")
        self.git("init", "-q")
        self.git("add", ".")
        self.git("-c", "user.name=Runner Test", "-c", "user.email=runner@example.invalid", "commit", "-qm", "fixture")
        self.sha = self.git("rev-parse", "HEAD")

    def git(self, *args):
        return subprocess.check_output(["git", "-C", str(self.root), *args], text=True).strip()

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
                    self.assertEqual((self.directory / "target.sha").read_text().strip(), self.sha)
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

    def test_dirty_request_refused(self):
        (self.directory / "status").write_text("idle\n")
        (self.root / "uncommitted.txt").write_text("preserve")
        result = subprocess.run(["bash", str(self.request)], capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 2)
        self.assertFalse((self.directory / "request").exists())

    def test_target_changed_after_queue(self):
        (self.directory / "status").write_text("queued\n")
        (self.directory / "target.sha").write_text(self.sha + "\n")
        (self.directory / "request").touch()
        (self.root / "uncommitted.txt").write_text("changed")
        result = subprocess.run(["bash", str(self.job), "begin"], capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 2)
        self.run_job("finish", "exit-code", "2")
        self.assertEqual((self.directory / "status").read_text().strip(), "fail")

    def test_pass_marker_does_not_override_changed_commit(self):
        (self.directory / "status").write_text("running\n")
        (self.directory / "target.sha").write_text(self.sha + "\n")
        (self.directory / "latest.log").write_text("VCAN integration PASS\n")
        (self.root / "new.txt").write_text("different commit")
        self.git("add", "new.txt")
        self.git("-c", "user.name=Runner Test", "-c", "user.email=runner@example.invalid", "commit", "-qm", "changed")
        self.run_job("finish", "success", "0")
        self.assertEqual((self.directory / "status").read_text().strip(), "fail")

    def test_staging_clean_detached_worktree(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "target"
            self.git("worktree", "add", "--detach", str(target), self.sha)
            directory = target / "build/pi-vcan-runner"
            directory.mkdir(parents=True)
            status = directory / "status"
            status.write_text("idle\n")
            (self.root / "new.txt").write_text("new commit")
            self.git("add", "new.txt")
            self.git("-c", "user.name=Runner Test", "-c", "user.email=runner@example.invalid", "commit", "-qm", "next")
            head = self.git("rev-parse", "HEAD")
            self.assertNotEqual(head, self.sha)
            try:
                # 要求中・実行中・別操作中に切り替えない。
                for value in ("queued", "running", "unknown"):
                    status.write_text(value + "\n")
                    with self.assertRaises(RuntimeError):
                        stage(self.root, target)
                status.write_text("idle\n")
                with (directory / "request.lock").open("a") as lock:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    with self.assertRaises(RuntimeError):
                        stage(self.root, target)
                (target / "local.txt").write_text("keep")
                with self.assertRaises(RuntimeError):
                    stage(self.root, target)
                (target / "local.txt").unlink()
                (self.root / "local.txt").write_text("keep source")
                with self.assertRaises(RuntimeError):
                    stage(self.root, target)
                (self.root / "local.txt").unlink()
                self.assertEqual(stage(self.root, target), head)
                self.assertEqual((target / "new.txt").read_text(), "new commit")
                self.assertEqual(self.git("rev-parse", "HEAD"), head)
            finally:
                self.git("worktree", "remove", str(target))


if __name__ == "__main__":
    unittest.main(verbosity=2)
