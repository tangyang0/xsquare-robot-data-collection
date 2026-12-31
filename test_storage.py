import unittest, tempfile, json, time, sys
from pathlib import Path
from unittest.mock import patch
import robot as r


class Storage(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.addCleanup(patch.stopall)
        for name, val in dict(
            FFMPEG=sys.executable,
            pending=set(),
            failures={},
            root=Path(tmp.name),
            db=None,
            batch="",
            reference=None,
            result={},
            running=True,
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

    def test_first(self):
        cur = self.start()
        self.assertEqual(r.request(dict(cmd="discard", episode=cur))["count"], 0)
        self.assertFalse(r.db)


if __name__ == "__main__":
    unittest.main()
