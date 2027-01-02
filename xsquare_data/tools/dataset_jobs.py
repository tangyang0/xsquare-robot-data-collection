"""Local web jobs for finalized episodes. No motion or SDK imports."""
import os
from pathlib import Path
import secrets
import subprocess
import sys
import tempfile
import threading
import time

from xsquare_data.paths import ROOT
from xsquare_data.playback.replay import history


class DatasetJobs:
    def __init__(self, root, output=None, python=None, *, profile="desktop"):
        self.profile = profile
        self.root = root
        self.output = output or Path.home() / "xsquare_exports"
        self.python = python or Path.home() / ".venvs/xsquare-export/bin/python"
        self.lock = threading.Lock()
        self.job = {}

    def handle(self, body):
        action = body["cmd"]
        if action == "list":
            return {"items": history(self.root), "output": str(self.output)}
        with self.lock:
            if action == "status":
                return self.job.copy()
            if action == "report":
                if self.job.get("kind") != "stats" or self.job.get("state") != "done":
                    raise ValueError("报告尚未生成")
                return {"html": Path(self.job["path"]).read_text(encoding="utf8")}
            if action not in ("stats", "export"):
                raise ValueError("未知操作")
            if self.job.get("state") == "running":
                raise ValueError("已有任务正在处理")
            ids = body.get("episodes")
            if not isinstance(ids, list) or not ids or not all(isinstance(i, str) for i in ids):
                raise ValueError("请先选择已保存的记录")
            ids = list(dict.fromkeys(ids))
            if not set(ids).issubset({item["id"] for item in history(self.root)}):
                raise ValueError("记录已变化，请刷新列表")
            if action == "export" and not self.python.is_file():
                raise ValueError("未安装 LeRobot 导出环境")
            stamp = time.strftime("%Y%m%d-%H%M%S") + "-" + secrets.token_hex(3)
            dest = self.output / (f"quality-{stamp}.html" if action == "stats" else f"lerobot-{stamp}")
            self.job = dict(kind=action, count=len(ids), state="running", path=str(dest))
            threading.Thread(target=self._run, args=(action, ids, dest), daemon=True).start()
            return self.job.copy()

    def _run(self, action, ids, dest):
        try:
            self.output.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory() as tmp:
                selection = Path(tmp) / "selected.txt"
                selection.write_text("\n".join(ids), encoding="utf8")
                python = self.python if action == "export" else sys.executable
                env = dict(os.environ, HF_HUB_OFFLINE="1", OMP_NUM_THREADS="1",
                           OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
                with (Path(tmp) / "job.log").open("w+b") as log:
                    result = subprocess.run([
                        "nice", "-n", "15", str(python), "-B", "-m", "xsquare_data.tools.dataset",
                        action, str(self.root), "--profile", self.profile, "--episode-list",
                        str(selection), "--output", str(dest),
                    ], env=env, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
                    if result.returncode or not dest.exists():
                        log.seek(max(0, log.tell()-4096))
                        message = log.read().decode(errors="replace").strip()
                        raise ValueError(message.split("ValueError: ")[-1] or "处理未完成")
            outcome = dict(state="done")
        except Exception as exc:
            outcome = dict(state="failed", message=str(exc))
        with self.lock:
            self.job.update(outcome)
