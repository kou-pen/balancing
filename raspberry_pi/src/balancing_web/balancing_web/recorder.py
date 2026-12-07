"""BOARD-PI-001: rosbag2記録を独立プロセスで管理する。駆動APIは持たない。"""
import os
import re
import shutil
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path

# 試験用の容量余裕。実機の記録量・ストレージ性能に合わせる値は未確定。
MIN_FREE_BYTES = 256 * 1024 * 1024
TOPIC = re.compile(r"/(?:[A-Za-z][A-Za-z0-9_]*|_[A-Za-z0-9_]+)(?:/[A-Za-z_][A-Za-z0-9_]*)*\Z")


class Recorder:
    """HTTPからは開始/停止受付のみ。待機・容量監視・終了確認は専用スレッド。"""

    def __init__(self, root, *, free=None, spawn=subprocess.Popen):
        self.root = Path(root).expanduser().resolve()
        self._free = free or (lambda: shutil.disk_usage(self.root).free)
        self._spawn = spawn
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closing = False
        self._graph = {}
        self._graph_at = None
        self._process = None
        self._log = None
        self._stop_at = None
        self._term_sent = False
        self._failure = None
        self._phase = "idle"
        self._path = None
        self._mode = None
        self._topics = []
        self._detail = ""
        self._exit_code = None
        self._thread = threading.Thread(target=self._run, name="bag-supervisor", daemon=True)
        self._thread.start()

    def update_graph(self, graph):
        """ROS executorが取得した公開トピックのコピー。HTTPスレッドからROS APIを呼ばない。"""
        # 記録側のファイルI/O中はこの周期の一覧更新を飛ばす。ROS executorを待たせない。
        if not self._lock.acquire(blocking=False):
            return
        try:
            self._graph = {name: sorted(types) for name, types in graph.items()
                           if TOPIC.fullmatch(name) and not any(p.startswith("_") for p in name.split("/"))
                           and len(types) == 1}
            self._graph_at = time.monotonic()
        finally:
            self._lock.release()

    def _graph_fresh(self):
        return self._graph_at is not None and time.monotonic() - self._graph_at < 2

    def snapshot(self):
        with self._lock:
            fresh = self._graph_fresh()
            return {"phase": self._phase, "path": str(self._path) if self._path else None,
                    "mode": self._mode, "topics": list(self._topics), "detail": self._detail,
                    "exit_code": self._exit_code, "graph_fresh": fresh,
                    "available": dict(self._graph) if fresh else {}}

    def start(self, mode, topics):
        """パス・オプションをクライアントに指定させない。要求は一件ずつ受理する。"""
        with self._lock:
            if self._closing or self._process is not None or self._phase in ("starting", "running", "stopping"):
                raise ValueError("recording already active or closing")
            if not self._graph_fresh():
                raise ValueError("ROS topic list unavailable")
            if mode not in ("selected", "all") or not isinstance(topics, list):
                raise ValueError("invalid recording mode")
            if mode == "selected":
                if (not topics or len(topics) > 256 or
                        any(not isinstance(t, str) or t not in self._graph for t in topics) or
                        len(set(topics)) != len(topics)):
                    raise ValueError("select distinct available topics")
            elif topics:
                raise ValueError("all mode must not include a topic list")
            self._mode, self._topics = mode, sorted(topics)
            self._path = self.root / ("bag_" + time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12])
            self._phase, self._detail = "starting", "start accepted; recorder not yet verified"
            self._exit_code, self._failure, self._stop_at = None, None, None
            self._term_sent = False
            self._wake.set()

    def stop(self):
        """非同期停止。重複停止は同じ停止処理に合流する。"""
        with self._lock:
            if self._phase == "starting" and self._process is None:
                self._phase, self._detail = "idle", "cancelled before process start"
            elif self._phase == "running":
                self._phase, self._detail = "stopping", "waiting for recorder to finalize"
            elif self._phase != "stopping":
                raise ValueError("no active recording")
            self._wake.set()

    def _launch(self):
        # ロック下での起動は専用スレッドのみ。subprocessにshellを使わない。
        try:
            self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
            if self._free() < MIN_FREE_BYTES:
                raise OSError("insufficient free space")
            self._log = self._path.with_suffix(".log").open("xb")
            args = ["ros2", "bag", "record", "--storage", "mcap", "--disable-keyboard-controls",
                    "--max-cache-size", "16777216", "--output", str(self._path)]
            args += ["--all-topics"] if self._mode == "all" else ["--topics", *self._topics]
            self._process = self._spawn(args, stdin=subprocess.DEVNULL, stdout=self._log,
                                        stderr=subprocess.STDOUT, start_new_session=True)
            # プロセス生存と実データ記録成立は区別する。
            self._phase, self._detail = "running", "recorder process active; message count unverified"
        except (OSError, ValueError) as exc:
            self._phase, self._detail = "error", str(exc)
            self._close_log()

    def _close_log(self):
        if self._log is not None:
            self._log.close()
            self._log = None

    def _signal(self, sig):
        try:
            os.killpg(self._process.pid, sig)
        except ProcessLookupError:
            pass

    def _tick(self):
        if self._phase == "starting":
            self._launch()
        p = self._process
        if p is None:
            return
        code = p.poll()
        if code is not None:
            self._exit_code = code
            # metadataの存在だけでは全メッセージの保存・整合性を保証しない。
            finalized = (self._phase == "stopping" and code == 0 and not self._failure
                         and (self._path / "metadata.yaml").is_file())
            self._phase = "finished" if finalized else "error"
            self._detail = ("recorder exited; metadata present" if finalized else
                            self._failure or f"recorder exited ({code}); finalization unverified")
            self._process = None
            self._close_log()
            return
        if self._phase == "running":
            try:
                if self._free() < MIN_FREE_BYTES:
                    raise OSError("insufficient free space")
            except OSError as exc:
                self._failure = str(exc)
                self._phase, self._detail = "stopping", self._failure
        if self._phase == "stopping":
            now = time.monotonic()
            if self._stop_at is None:
                self._signal(signal.SIGINT)
                self._stop_at = now
            elif now - self._stop_at >= 8:
                self._failure = self._failure or "recorder shutdown timeout"
                self._signal(signal.SIGKILL)
            elif now - self._stop_at >= 5 and not self._term_sent:
                self._term_sent = True
                self._failure = self._failure or "recorder shutdown timeout"
                self._signal(signal.SIGTERM)

    def _run(self):
        while True:
            self._wake.wait(.1)
            self._wake.clear()
            with self._lock:
                self._tick()
                if self._closing and self._process is None:
                    return

    def close(self):
        """通常終了時に記録を閉じる。強制終了・電断での回復は保証しない。"""
        with self._lock:
            self._closing = True
            if self._phase == "starting":
                self._phase = "idle"
            elif self._phase == "running":
                self._phase = "stopping"
            self._wake.set()
        self._thread.join()
