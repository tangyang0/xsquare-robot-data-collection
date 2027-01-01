import os
from pathlib import Path
import tempfile
import unittest

from xsquare_data.recording.workers import CaptureWriter


class WriterTests(unittest.TestCase):
    def test_batches_and_tail(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "samples.tmp"
            stream = CaptureWriter(path)
            self.assertNotEqual(stream.proc.pid, os.getpid())
            pieces = [os.urandom(n) for n in (24, 765, 650000, 137, 420000, 3)]
            for p in pieces:
                stream.write(p)
            stream.close()
            self.assertEqual(path.read_bytes(), b"".join(pieces))
            self.assertEqual(stream.proc.returncode, 0)
            with self.assertRaises(FileExistsError):
                CaptureWriter(path)

    def test_writer_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "samples.tmp"
            stream = CaptureWriter(path)
            stream.write(b"pending")
            stream.proc.kill()
            stream.proc.wait()
            with self.assertRaises(OSError):
                stream.close()
            self.assertTrue(path.exists())
            self.assertTrue(stream.sock._closed)
