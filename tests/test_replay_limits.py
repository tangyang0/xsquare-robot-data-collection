"""Offline checks for the shared replay configuration."""

import ast
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from xsquare_data.paths import ROOT
from xsquare_data.playback.replay_limits import CONFIG_PATH, load_limits


class ReplayLimitTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.path = self.root / "config" / CONFIG_PATH.name
        self.path.parent.mkdir()
        self.raw = json.loads(CONFIG_PATH.read_text())

    def test_notes_cover_all_fields_without_changing_values(self):
        for group in self.raw.values():
            notes = group.pop("_说明")
            self.assertEqual(group.keys(), notes.keys())
            self.assertTrue(all(note.strip() for note in notes.values()))
        self.path.write_text(json.dumps(self.raw))
        self.assertEqual(load_limits(self.path), load_limits())

    def test_each_limit_has_a_consumer(self):
        # Include local section aliases and the generated browser settings.
        used = set()
        for path in (ROOT / "xsquare_data").rglob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if not isinstance(node, ast.Attribute):
                    continue
                owner = ast.unparse(node.value)
                if owner.startswith(("LIMITS.", "self.trajectory")):
                    used.add((owner.split(".")[-1], node.attr))
                elif owner in ("wheel", "rest", "desktop"):
                    used.add(("wheeled" if owner == "wheel" else owner, node.attr))
        html = (ROOT / "web/replay.html").read_text()
        for section, fields in self.raw.items():
            for name in fields.keys() - {"_说明"}:
                if section == "browser_ms":
                    self.assertIn("replayTimes." + name, html)
                else:
                    self.assertIn((section, name), used)

    def test_worker_and_ui_use_configured_timeouts(self):
        from unittest.mock import patch
        from xsquare_data.desktop import app, four_stream
        self.raw["timeouts_ms"].update(four_status_age=2101, four_discovery=3102)
        self.raw["trajectory"]["max_gap_ms"] = 87
        self.path.write_text(json.dumps(self.raw))
        limits = load_limits(self.path)
        with patch.object(four_stream, "LIMITS", limits), patch.object(app, "LIMITS", limits):
            code = four_stream.worker_code()
            compile(code, "<four_stream>", "exec")
            self.assertIn("STATUS_AGE_MS = 2101", code)
            self.assertIn("DISCOVERY_MS = 3102", code)
            self.assertIn("87 ms", app.render_page("/replay"))

    def test_invalid_settings_do_not_silently_fall_back(self):
        for bad in (False, None, "0.1", 0, -1, float("nan"), float("inf")):
            with self.subTest(bad=bad):
                self.raw["tracking"]["moving_rad"] = bad
                self.path.write_text(json.dumps(self.raw))
                with self.assertRaisesRegex(ValueError, "tracking.moving_rad"):
                    load_limits(self.path)
        del self.raw["tracking"]["moving_rad"]
        self.path.write_text(json.dumps(self.raw))
        with self.assertRaisesRegex(ValueError, "moving_rad"):
            load_limits(self.path)

    def test_both_profiles_load_the_same_snapshot(self):
        # Model a service restart with a temporary config, never edit the live tree.
        script = """
import json, sys
from pathlib import Path
from xsquare_data import paths
paths.ROOT = Path(sys.argv[1])
from xsquare_data.desktop import app, source_replay
from xsquare_data.playback import motion_replay as motion
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.wheeled import grid
web = app.render_page('/replay').split('const replayTimes=')[1].splitlines()[0]
print(json.dumps([motion.TRACKING_RAD, source_replay.TRACKING_RAD, grid.TRACKING_RAD,
                  LIMITS.trajectory.adjacent_target_rad,
                  motion.VEL[-1], motion.ACC[0], json.loads(web)]))
"""
        for moving, adjacent in [(0.06, 0.08), (0.1, 0.08), (0.1, 0.12)]:
            with self.subTest(moving=moving):
                self.raw["tracking"]["moving_rad"] = moving
                self.raw["trajectory"]["adjacent_target_rad"] = adjacent
                self.raw["motion"].update(gripper_speed_rad_s=.41, joint_accel_rad_s2=.92)
                self.raw["browser_ms"]["heartbeat_interval"] = 81
                self.path.write_text(json.dumps(self.raw))
                values = json.loads(subprocess.check_output(
                    [sys.executable, "-B", "-c", script, str(self.root)], cwd=ROOT,
                    text=True,
                ))
                self.assertEqual(values[:3], [moving] * 3)
                self.assertAlmostEqual(values[3], adjacent)
                self.assertEqual(values[4:], [.41, .92, {k: v for k, v in self.raw["browser_ms"].items() if k != "_说明"}])
