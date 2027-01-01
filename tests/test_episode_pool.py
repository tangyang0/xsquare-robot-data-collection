import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from xsquare_data.tools import episode_pool


def simulate(job):
    root, index, failure = job
    with (root / str(index)).open("a") as f:
        f.write("attempt\n")
    if index == 4:
        if failure == "broken" and (root / str(index)).read_text().count("attempt") == 1:
            os._exit(1)
        if failure == "memory":
            raise MemoryError()
        if failure == "bad":
            raise ValueError("invalid source")
    return index


class PoolTests(unittest.TestCase):
    def run_jobs(self, failure):
        with tempfile.TemporaryDirectory() as tmp:
            jobs = [(Path(tmp), i, failure) for i in range(9)]
            with patch.object(episode_pool, "ProcessPoolExecutor",
                              wraps=episode_pool.ProcessPoolExecutor) as pool:
                result = list(episode_pool.ordered_results(simulate, jobs))
                self.assertEqual(result, list(range(9)))
                self.assertEqual((Path(tmp) / "0").read_text(), "attempt\n")
                return [c.kwargs["max_workers"] for c in pool.call_args_list]

    def test_regular(self):
        self.assertEqual(self.run_jobs(None), [4])

    def test_process_loss(self):
        self.assertEqual(self.run_jobs("broken"), [4, 2])

    def test_bad_source(self):
        with self.assertRaisesRegex(ValueError, "invalid source"):
            self.run_jobs("bad")

    def test_persistent_resource_error(self):
        with self.assertRaises(MemoryError):
            self.run_jobs("memory")
