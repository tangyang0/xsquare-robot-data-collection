"""Offline regression checks for paths used outside the project directory."""

import os
from importlib.util import find_spec
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from xsquare_data.desktop.app import render_page
from xsquare_data.paths import ROOT
from xsquare_data.playback.replay_session import WORKER
from xsquare_data.recording import runstream


class Layout(unittest.TestCase):
    def test_pages_and_container_script(self):
        for url in ("/", "/replay"):
            page = render_page(url)
            self.assertIn("<html", page)
            self.assertNotIn("__TOKEN__", page)
        with patch.object(runstream, "launch") as launch:
            runstream.stream()
        script = launch.call_args.args[0][-1]
        self.assertNotIn("from topics import topics", script)
        compile(script, "streams.py", "exec")

    def test_wheeled_pages(self):
        home = (ROOT / "web/index.html").read_text()
        replay = (ROOT / "web/replay.html").read_text()
        self.assertIn("回零并录制", home)
        self.assertIn('href="/replay"', home)
        self.assertIn('id="physical"', replay)
        self.assertIn('id="charts"', replay)
        self.assertIn('replayButton.onclick=toggleReplay', replay)
        for obsolete in ('id="side"', 'id="joint"', 'reviewMotion'):
            self.assertNotIn(obsolete, replay)
        for obsolete in ("takeover_", "takeReplay", "释放占用"):
            self.assertNotIn(obsolete, home + replay)

    def test_desktop_without_sdk(self):
        subprocess.run(
            [sys.executable, "-S", "-c",
             "import sys; from xsquare_data.desktop.app import render_page; "
             "from xsquare_data.desktop.motion import DesktopSession; "
             "DesktopSession(); render_page('/'); render_page('/replay'); "
             "assert 'xsquare_robot' not in sys.modules"],
            cwd=ROOT, check=True, timeout=10,
        )

    @unittest.skipUnless(find_spec("xsquare_robot"), "requires the independent wheel")
    def test_installed_workers_refuse_missing_device_config(self):
        with tempfile.TemporaryDirectory() as home:
            env = dict(os.environ, XSQUARE_ROBOT_HOME=home)
            for args, reason in (
                (["-m", WORKER, home], "wheeled.json"),
                (["-c", "from xsquare_data.desktop.motion import DesktopIO; "
                  "from xsquare_data.site_config import robot_home; "
                  "DesktopIO(robot_home(), lambda: False).connect()"], "desktop.json"),
            ):
                result = subprocess.run(
                    [sys.executable, *args], cwd=ROOT, env=env, input="[]\n",
                    text=True, capture_output=True, timeout=30,
                )
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(reason, result.stdout + result.stderr)

    def test_absolute_entrypoints(self):
        with tempfile.TemporaryDirectory() as cwd:
            subprocess.run(
                [sys.executable, str(ROOT / "desktop.py"), "--help"],
                cwd=cwd, check=True, stdout=subprocess.PIPE, timeout=10,
            )
            # Use the same module path and working directory as the child process.
            subprocess.run(
                [sys.executable, "-S", "-c",
                 "import importlib, sys; importlib.import_module(sys.argv[1]); "
                 "assert 'xsquare_robot' not in sys.modules", WORKER],
                cwd=ROOT, check=True, timeout=10,
            )
