"""Local, synthetic tests. No SDK, service manager or live control."""
import json
import subprocess
import sys
import threading
import time
import unittest
import urllib.request
from contextlib import contextmanager
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from tests import test_dataset
from xsquare_data.desktop import app
from xsquare_data.desktop.datasets import DatasetJobs


@contextmanager
def fixture(python):
    case = test_dataset.DatasetTests()
    case.setUp()
    rec = app.r
    try:
        for task in ("sample switch", "pick cube"):
            folder = case.record("2027-01-02", task)
            subprocess.run([str(test_dataset.FFMPEG), "-loglevel", "error", "-f", "lavfi",
                            "-i", "testsrc2=size=64x48:rate=30", "-frames:v", "6",
                            "-c:v", "libx264", str(folder/"clip.mp4")], check=True)
        with ThreadingHTTPServer(("127.0.0.1", 0), app.Handler) as http, patch.multiple(
            rec, root=case.root, keep_raw_data=False, db=None, capture_task="",
            request=lambda body: dict(capture_task="", active=False, stream_names=[], exporting=0)
        ):
            http.motion = SimpleNamespace(active=False, checking=False, resume_key="")
            http.datasets = DatasetJobs(case.root, case.output, python)
            thread = threading.Thread(target=http.serve_forever, daemon=True)
            thread.start()
            try:
                yield f"http://127.0.0.1:{http.server_port}"
            finally:
                http.shutdown()
                thread.join()
    finally:
        case.doCleanups()


class WebTests(unittest.TestCase):
    def test_routes(self):
        with fixture(Path(sys.executable)) as base:
            def post(cmd, path="/dataset-api", **kwargs):
                data = json.dumps(dict(cmd=cmd, **kwargs)).encode()
                req = urllib.request.Request(base+path, data, {"Origin":base, "X-Key":app.TOKEN})
                with urllib.request.urlopen(req) as response:
                    return json.load(response)
            self.assertTrue(post("set_raw", "/api", enabled=True)["keep_raw_data"])
            with patch.object(app.r, "db", True):
                self.assertIn("error", post("set_raw", "/api", enabled=False))
            self.assertTrue(post("status", "/api")["keep_raw_data"])
            items = post("list")["items"]
            self.assertEqual(len(items), 2)
            self.assertIn("error",post("export", episodes=["../../demo"]))
            self.assertEqual(post("stats", episodes=[i["id"] for i in items])["count"], 2)
            for _ in range(100):
                if post("status")["state"] != "running":
                    break
                time.sleep(.05)
            self.assertIn("sample switch", post("report")["html"])
            self.assertIn("pick cube", post("report")["html"])
