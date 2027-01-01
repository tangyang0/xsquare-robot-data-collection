import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from xsquare_data.recording import recorder as r


class ProgressTests(unittest.TestCase):
    def test_recording_queue_publish_and_reopen(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            batch = r.daily_batch("demo")
            base = root / batch
            one = base / "episode_000001"
            three = base / "episode_000003"
            one.mkdir(parents=True)
            (one/"episode.json").touch()
            pending = base/".pending-abc"
            foreign = root/"other"/".pending-xyz"
            with patch.multiple(r, root=root, batch=batch, capture_task="demo", db=True,
                                final=base/"episode_000004", pending={pending,foreign},
                                pending_targets={pending:three,foreign:foreign.parent/one.name}):
                self.assertEqual(r.recording_progress(), dict(current_number=4, submitted=2,
                                                               task_exporting=1, count=1))
                r.db = None
                r.batch = ""
                self.assertIsNone(r.recording_progress()["current_number"])
                self.assertEqual(r.recording_progress()["submitted"],2)
                three.mkdir()
                (three/"episode.json").touch()
                self.assertEqual(r.recording_progress(), dict(current_number=None, submitted=2,
                                                               task_exporting=0, count=2))
                r.pending.clear()
                (three/"episode.json").unlink()
                self.assertEqual(r.recording_progress()["submitted"],1)
