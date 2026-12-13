#!/usr/bin/env python3
"""通常ユーザーで現在の確定コミットを専用vcan checkoutへ配置する。"""
import fcntl
import os
import subprocess
import sys
from pathlib import Path

TARGET = Path("/home/dev-admin/chatgpt-workspace/balancing-vcan-runner")


def git(root, *args):
    return subprocess.check_output(["git", "-C", str(root), *args], text=True).strip()


def stage(source: Path, target: Path) -> str:
    """同じリポジトリのclean worktreeのみ。要求中・実行中の切替は禁止。"""
    if os.geteuid() == 0:
        raise RuntimeError("Refusing root target staging")
    source, target = source.resolve(), target.resolve()
    directory = target / "build/pi-vcan-runner"
    # 初回の管理者による固定runner登録が完了してから使用する。
    if not (directory / "status").is_file():
        raise RuntimeError("Install the dedicated runner first")
    with (directory / "request.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("Runner request or target update in progress") from exc
        if (directory / "request").exists() or (directory / "status").read_text().strip() not in ("idle", "pass", "fail"):
            raise RuntimeError("Runner is not idle")
        if git(source, "rev-parse", "--path-format=absolute", "--git-common-dir") != git(target, "rev-parse", "--path-format=absolute", "--git-common-dir"):
            raise RuntimeError("Test checkout must belong to the same repository")
        if git(source, "status", "--porcelain", "--untracked-files=normal") or git(target, "status", "--porcelain", "--untracked-files=normal"):
            raise RuntimeError("Both checkouts must be clean; commit changes first")
        # 専用のdetached worktreeだけを切り替える。通常開発ブランチは変更しない。
        if git(target, "rev-parse", "--abbrev-ref", "HEAD") != "HEAD":
            raise RuntimeError("Test checkout must be detached")
        sha = git(source, "rev-parse", "HEAD")
        subprocess.run(["git", "-C", str(target), "switch", "--detach", sha], check=True)
        if git(target, "rev-parse", "HEAD") != sha or git(target, "status", "--porcelain", "--untracked-files=normal"):
            raise RuntimeError("Test checkout does not match requested commit")
        return sha


def main():
    if len(sys.argv) != 1:
        raise RuntimeError("No arguments accepted; stage the current checkout HEAD")
    # スクリプト所在のリポジトリを使用。cwdを別の作業先にしても混同しない。
    print("VCAN staged commit", stage(Path(__file__).resolve().parents[1], TARGET))


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, subprocess.CalledProcessError) as exc:
        print(exc, file=sys.stderr)
        sys.exit(2)
