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
TOPIC = re.compile(r"(?:/[A-Za-z][A-Za-z0-9_]*)+\Z")


class Recorder:
    """HTTPからは開始/停止受付のみ。待機・容量監視・終了確認は専用スレッド。"""

    def __init__(self, root, *, free=None, spawn=subprocess.Popen):
        self.root = Path(root).expanduser().resolve()
        self._free = free or (lambda: shutil.disk_usage(self.root).free)
        self._spawn = spawn
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._closing = False
        self._launching = False
        self._graph = {}
        self._graph_at = None
        self._process = None
        self._stop_at = None
        self._term_sent = False
        self._kill_sent = False
        self._last_free_at = None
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
                           if TOPIC.fullmatch(name) and len(types) == 1}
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
            if self._closing or self._launching or self._process is not None or self._phase in ("starting", "running", "stopping"):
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
            self._kill_sent = False
            self._last_free_at = None
            self._wake.set()

    def stop(self):
        """非同期停止。重複停止は同じ停止処理に合流する。"""
        with self._lock:
            if self._phase == "starting" and not self._launching:
                self._phase, self._detail = "idle", "cancelled before process start"
            elif self._phase == "starting":
                self._phase, self._detail = "stopping", "stop requested during process start"
            elif self._phase == "running":
                self._phase, self._detail = "stopping", "waiting for recorder to finalize"
            elif self._phase != "stopping":
                raise ValueError("no active recording")
            self._wake.set()

    def _launch(self, path, mode, topics):
        # 専用スレッドだけがプロセスとログを所有する。I/O中は状態ロックを取らない。
        log = None
        log_path = path.with_suffix(".log")
        created = False
        try:
            self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
            if self._free() < MIN_FREE_BYTES:
                raise OSError("insufficient free space")
            self._last_free_at = time.monotonic()
            # 容量確認の間に停止された場合は起動しない。
            with self._lock:
                if self._closing or self._phase == "stopping":
                    self._phase, self._detail = "idle", "cancelled before process start"
                    self._launching = False
                    return
            log = log_path.open("xb")
            created = True
            args = ["ros2", "bag", "record", "--storage", "mcap", "--disable-keyboard-controls",
                    "--max-cache-size", "16777216", "--output", str(path)]
            args += ["--all-topics"] if mode == "all" else ["--topics", *topics]
            process = self._spawn(args, stdin=subprocess.DEVNULL, stdout=log,
                                  stderr=subprocess.STDOUT, start_new_session=True)
            log.close()
            log = None
        except Exception as exc:
            if log is not None:
                log.close()
            # 起動失敗時の空ログだけ削除。既存ファイルや診断内容を削除しない。
            if created:
                try:
                    if log_path.stat().st_size == 0:
                        log_path.unlink()
                except OSError:
                    pass
            with self._lock:
                self._phase, self._detail = "error", str(exc)
                self._launching = False
            return
        with self._lock:
            self._process = process
            self._launching = False
            if self._closing or self._phase == "stopping":
                self._phase, self._detail = "stopping", "waiting for recorder to finalize"
            else:
                self._phase, self._detail = "running", "recorder process active; message count unverified"

    def _signal(self, process, sig):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass

    def _tick(self):
        with self._lock:
            launch = self._phase == "starting" and not self._closing
            if launch:
                self._launching = True
                path, mode, topics = self._path, self._mode, list(self._topics)
        if launch:
            self._launch(path, mode, topics)
        # _processはworkerだけが変更する。HTTP側はphase変更のみ。
        p = self._process
        if p is None:
            return
        code = p.poll()
        if code is not None:
            metadata = (self._path / "metadata.yaml").is_file()
            with self._lock:
                self._exit_code = code
                finalized = (self._phase == "stopping" and code == 0 and not self._failure
                             and metadata)
                self._phase = "finished" if finalized else "error"
                self._detail = ("recorder exited; metadata present" if finalized else
                                self._failure or f"recorder exited ({code}); finalization unverified")
                self._process = None
            return
        with self._lock:
            running = self._phase == "running"
        if running:
            now = time.monotonic()
            if self._last_free_at is None or now - self._last_free_at >= 1.0:
                self._last_free_at = now
                try:
                    if self._free() < MIN_FREE_BYTES:
                        raise OSError("insufficient free space")
                except OSError as exc:
                    with self._lock:
                        self._failure = str(exc)
                        self._phase, self._detail = "stopping", self._failure
        sig = None
        with self._lock:
            if self._phase == "stopping":
                now = time.monotonic()
                if self._stop_at is None:
                    sig, self._stop_at = signal.SIGINT, now
                elif now - self._stop_at >= 8 and not self._kill_sent:
                    self._kill_sent = True
                    self._failure = self._failure or "recorder shutdown timeout"
                    sig = signal.SIGKILL
                elif now - self._stop_at >= 5 and not self._term_sent:
                    self._term_sent = True
                    self._failure = self._failure or "recorder shutdown timeout"
                    sig = signal.SIGTERM
        if sig is not None:
            self._signal(p, sig)

    def _run(self):
        while True:
            with self._lock:
                if self._closing and self._process is None and not self._launching:
                    return
                active = (self._process is not None or self._launching or
                          self._phase in ("starting", "running", "stopping"))
            self._wake.wait(.1 if active else None)
            self._wake.clear()
            self._tick()

    def close(self, timeout=10):
        """終了を有界に待つ。I/O固着や電断時の確定を成功扱いしない。"""
        with self._lock:
            self._closing = True
            if self._phase == "starting":
                self._phase = "stopping" if self._launching else "idle"
            elif self._phase == "running":
                self._phase = "stopping"
            self._wake.set()
        self._thread.join(timeout=timeout)
        if self._thread.is_alive():
            raise RuntimeError("recorder shutdown timed out; finalization unverified")
