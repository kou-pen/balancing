#!/usr/bin/env python3
"""Pi環境構築の非破壊モードと失敗時停止を、実際にbashで確認する。"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "tools/setup_pi_ros_jazzy.sh"


class TestSetup(unittest.TestCase):
    def run_script(self, *args, env=None):
        return subprocess.run(["bash", str(SCRIPT), *args], cwd=ROOT, env=env,
                              text=True, capture_output=True, timeout=20)

    def supported(self):
        release = Path("/etc/os-release")
        if not release.exists():
            return False
        os_info = dict(line.split("=", 1) for line in release.read_text().splitlines()
                       if "=" in line)
        if os_info.get("ID", "").strip('"') != "ubuntu" or \
                os_info.get("VERSION_CODENAME", "").strip('"') != "noble" or \
                os_info.get("VERSION_ID", "").strip('"') != "24.04":
            return False
        return subprocess.check_output(["dpkg", "--print-architecture"],
                                       text=True).strip() in {"amd64", "arm64"}

    def test_help_syntax_and_invalid_option(self):
        # helpはOS判定より前。別OSのホスト試験にも依存させない。
        subprocess.run(["bash", "-n", str(SCRIPT)], check=True)
        result = self.run_script("--help")
        self.assertEqual(result.returncode, 0)
        for flag in ("--plan", "--check", "--build"):
            self.assertIn(flag, result.stdout)
        self.assertEqual(self.run_script("--unknown").returncode, 2)
        self.assertEqual(self.run_script("--plan", "--build").returncode, 2)

    def test_plan_and_missing_dependency_check(self):
        if not self.supported():
            self.skipTest("Ubuntu noble amd64/arm64 required")
        with tempfile.TemporaryDirectory() as tmp:
            # 変更系コマンドが呼ばれたら記録する。dpkg-queryは未導入を模擬する。
            path = Path(tmp)
            marker = path / "mutations"
            for name in ("sudo", "curl", "apt-get", "add-apt-repository", "rosdep", "colcon"):
                p = path / name
                p.write_text('#!/bin/bash\nprintf "%s\\n" "$0 $*" >> "$MUTATION_LOG"\nexit 97\n')
                p.chmod(0o755)
            p = path / "dpkg-query"
            p.write_text("#!/bin/bash\nexit 1\n")
            p.chmod(0o755)
            env = {**os.environ, "PATH": tmp + ":" + os.environ["PATH"],
                   "MUTATION_LOG": str(marker)}
            plan = self.run_script("--plan", env=env)
            self.assertEqual(plan.returncode, 0, plan.stderr)
            for package in ("ros-jazzy-rmw-zenoh-cpp", "ros-jazzy-ros2-socketcan",
                            "ros-jazzy-twist-mux", "ros-jazzy-rosbag2",
                            "ros-jazzy-rosbag2-storage-mcap", "python3-flask",
                            "python3-colcon-common-extensions", "can-utils"):
                self.assertIn(package, plan.stdout)
            self.assertRegex(plan.stdout, r"SHA256: [0-9a-f]{64}")
            check = self.run_script("--check", env=env)
            self.assertEqual(check.returncode, 1)
            self.assertIn("MISSING: ros-jazzy-ros-base", check.stderr)
            self.assertIn("MISSING: ros2-apt-source", check.stderr)
            self.assertFalse(marker.exists(), "plan/check must not mutate the environment")
            # sudo拒否後にAPTを呼ばない。root実行はそもそも拒否する。
            env.pop("ROS_DISTRO", None)
            install = self.run_script(env=env)
            self.assertNotEqual(install.returncode, 0)
            if os.geteuid() != 0:
                self.assertEqual(install.returncode, 97)
                self.assertEqual(len(marker.read_text().splitlines()), 1)
                self.assertTrue(marker.read_text().strip().endswith("sudo -v"))
            else:
                self.assertFalse(marker.exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
