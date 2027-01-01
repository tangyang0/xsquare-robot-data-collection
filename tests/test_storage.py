import unittest, tempfile, json, time, sys
from pathlib import Path
from unittest.mock import patch
from xsquare_data.recording import recorder as r


class Storage(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.addCleanup(patch.stopall)
        for name, val in dict(
            FFMPEG=sys.executable,
            pending=set(),
            failures={},
            root=Path(tmp.name).resolve(),
            db=None,
            batch="",
            reference=None,
            result={},
            running=True,
            free=lambda: 15.0,
            checks=lambda: [],
            posture={3: (0, 0), 4: (0,), 5: (0, 0, 0)},
        ).items():
            patch.object(r, name, val).start()

    def start(self):
        r.begin("test")
        import struct

        b = (
            bytes.fromhex("00010000")
            + struct.pack("<III", 0, 1, 1)
            + bytes(4)
            + struct.pack("<7d", 0, 0, 0, 0, 0, 0, 1)
        )
        r.db.write(r.HEADER.pack(8, 1, 2, len(b)) + b)
        r.counts[8] = 1
        r.first[8] = 1
        r.prev[8] = 1
        r.db.flush()
        return r.folder.name

    def test_discard(self):
        prev = self.start()
        r.request(dict(cmd="save", episode=prev))
        for _ in range(100):
            if not r.pending:
                break
            time.sleep(0.02)
        self.assertFalse(r.pending)
        self.assertFalse(r.failures)
        old = r.final
        self.assertFalse((old / "raw.sqlite").exists())
        self.assertFalse((old / "quality.json").exists())
        self.assertIn("stats", json.loads((old / "episode.json").read_text()))
        cur = self.start()
        with self.assertRaises(ValueError):
            r.request(dict(cmd="discard", episode=prev))
        self.assertTrue(r.db)
        response = r.request(dict(cmd="discard", episode=cur))
        self.assertFalse(r.folder.exists())
        self.assertTrue((old / "follower/left_arm_pose.csv").exists())
        self.assertEqual(response["count"], 1)
        with self.assertRaises(ValueError):
            r.request(dict(cmd="discard", episode=cur))
        r.result = {}
        r.restore()
        self.assertEqual(r.result["path"], str(old))
        self.assertEqual(
            r.request(dict(cmd="exclude", episode=r.batch + "/" + old.name))["count"], 0
        )
        self.assertTrue(
            (
                r.root / ".excluded" / r.batch / old.name / "follower/left_arm_pose.csv"
            ).exists()
        )

    def test_excluded_number_can_be_reused_and_excluded_again(self):
        for n in range(3):
            self.assertEqual(r.next_number("test"), 1)
            self.start()
            dest = r.final
            self.assertEqual(dest.name, "episode_000001")
            r.discard(r.folder.name)
            dest.mkdir()
            (dest / "episode.json").write_text(json.dumps({"state": "saved", "copy": n}))
            r.result = {"path": str(dest)}
            r.exclude(r.batch + "/" + dest.name)
        copies = (r.root / ".excluded" / r.batch).glob("*/episode.json")
        self.assertEqual(sorted(json.loads(p.read_text())["copy"] for p in copies), [0, 1, 2])
        self.assertEqual(r.next_number("test"), 1)

    def test_per_task_numbers_and_pending_exports(self):
        with patch.object(r, "enqueue"):
            self.start()
            self.assertEqual(r.final.name, "episode_000001")
            r.finish()
            r.begin("another")
            self.assertEqual(r.final.name, "episode_000001")
            r.discard(r.folder.name)
            r.begin("test")
            self.assertEqual(r.final.name, "episode_000002")
            r.discard(r.folder.name)
            r.restore()
            r.begin("another")
            self.assertEqual(r.final.name, "episode_000001")
            r.discard(r.folder.name)

    def test_old_mixed_batch_preserves_ids(self):
        base = r.root / "20270101_181713_d764"
        for n, task in [(3, "validation"), (4, "sample switch")]:
            f = base / f"episode_{n:06}"
            f.mkdir(parents=True)
            (f / "episode.json").write_text(
                json.dumps(dict(task=task, seconds=1, state="saved"))
            )
        from xsquare_data.playback.replay import history
        items = history(r.root)
        self.assertEqual([x["number"] for x in items], [1, 1])
        self.assertTrue(items[0]["id"].endswith("episode_000004"))
        self.assertEqual(r.next_number("sample switch"), 1)
        self.assertEqual(r.next_number("new"), 1)

    def test_daily_tasks_and_review(self):
        from urllib.parse import quote
        from xsquare_data.playback.replay import route
        from xsquare_data.recording import layout

        task = "开关 #1"
        with patch.object(layout.time, "strftime", return_value="2027-01-01"):
            batch = layout.daily_batch(task)
            self.assertEqual(batch, "2027-01-01/开关 #1")
            record = batch + "/episode_000001"
            (r.root / record).mkdir(parents=True)
            self.assertEqual(r.next_number(task), 2)
            self.assertEqual(route("/review/" + quote(record) + "/data")[1], record)
            self.assertIsNone(route("/review/2027-01-01/%2e%2e/episode_000001/data"))
        with patch.object(layout.time, "strftime", return_value="2027-01-02"):
            self.assertEqual(r.next_number(task), 1)

    def test_first(self):
        cur = self.start()
        self.assertEqual(r.request(dict(cmd="discard", episode=cur))["count"], 0)
        self.assertFalse(r.db)


if __name__ == "__main__":
    unittest.main()
