import json, sys, tempfile, time, unittest, struct, os
from unittest.mock import patch
from pathlib import Path
from xsquare_data.recording import recorder as r
from xsquare_data.recording.topics import canonical, topics, ALIASES
from xsquare_data.recording.export_episode import HEADER, queued


class Recovery(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.addCleanup(patch.stopall)
        for key, val in dict(
            root=Path(temp.name).resolve(),
            FFMPEG=sys.executable,
            db=None,
            running=True,
            reference=None,
            batch="",
            failures={},
            pending=set(),
            free=lambda: 15.0,
            checks=lambda: [],
            posture={3: (0, 0), 4: (0,), 5: (0, 0, 0)},
            result={},
        ).items():
            patch.object(r, key, val).start()

    def test_rename(self):
        names = {v: k for k, v in ALIASES.items()}
        old = [(names.get(k, k), p, t) for k, p, t in topics]
        m = canonical(
            dict(
                topics=old,
                stats={k: 1 for k, _, _ in old},
                files={k: k for k, _, _ in old},
            )
        )
        self.assertEqual(m, canonical(m))
        self.assertEqual(set(m["stats"]), set(k for k, _, _ in topics))
        self.assertEqual(m["topics"], topics)
        self.assertEqual(len(m["files"]), 22)

    def test_recovery(self):
        r.begin("test")
        b = (
            bytes.fromhex("00010000")
            + struct.pack("<III", 0, 1, 1)
            + bytes(4)
            + struct.pack("<7d", 0, 0, 0, 0, 0, 0, 1)
        )
        for t in (1, 1, 3):
            r.db.write(HEADER.pack(8, t, t, len(b)) + b)
        r.db.write(b"broken")
        r.db.close()
        r.db = None
        path = r.folder / "samples.tmp"
        self.assertEqual(len(list(queued(path, True))), 3)
        with self.assertRaises(struct.error):
            list(queued(path))
        r.restore()
        r.resume()
        for _ in range(100):
            if not r.pending:
                break
            time.sleep(0.025)
        self.assertFalse(r.failures)
        m = json.loads((r.final / "episode.json").read_text())
        self.assertTrue(m["recovered"])
        self.assertEqual(m["stats"]["left_arm_pose"]["duplicates"], 1)
        self.assertTrue(m["warnings"])
        self.assertFalse(path.exists())
        with self.assertRaises(ValueError):
            r.exclude("another/" + r.final.name)
        self.assertTrue(r.final.exists())
        r.request(dict(cmd="reset"))
        r.restore()
        self.assertFalse(r.batch)

    def test_stalled_pipe(self):
        fd, w = os.pipe()
        try:
            with (
                os.fdopen(fd, "rb") as pipe,
                patch.object(r.select, "select", return_value=([], [], [])),
                patch.object(r.time, "monotonic", side_effect=[0, 11]),
            ):
                with self.assertRaises(TimeoutError):
                    next(r.packets(pipe))
        finally:
            os.close(w)

    def test_backlog(self):
        r.pending.update(range(4))
        with self.assertRaises(ValueError):
            r.prepare()

    def test_full_disk(self):
        with patch.object(r, "free", return_value=2):
            with self.assertRaises(ValueError):
                r.prepare()

    def test_drift(self):
        r.reference = r.posture.copy()
        for i, v in [
            (3, (0.02, 0)),
            (4, (0.006,)),
            (5, (0, 0.011, 0)),
            (5, (0, 0, 0.03)),
        ]:
            r.posture = r.reference.copy()
            r.posture[i] = v
            self.assertTrue(r.offsets())


if __name__ == "__main__":
    unittest.main()
