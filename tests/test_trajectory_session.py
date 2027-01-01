import unittest

from xsquare_data.playback.trajectory_session import ReplayInterrupted, run_timed


class Driver:
    def __init__(self):
        self.now = 0
        self.sent = []
        self.cancelled = False
        self.confirmed = False
        self.stall = 0
        self.error = False

    def check(self):
        if self.error:
            raise ReplayInterrupted("no lease")

    def send_pair(self, index):
        self.sent.append(index)
        if index == 0:
            self.now += self.stall

    def cancel_and_confirm(self):
        self.cancelled = True

    def finished(self):
        return True

    def confirm_endpoint(self):
        self.confirmed = True

    def sleep(self, seconds):
        self.now += round(seconds * 1e9)

    def run(self, offsets=range(0, 25_000_000, 5_000_000)):
        return run_timed(
            self,
            offsets,
            10_000_000,
            watchdog_ns=15_000_000,
            clock=lambda: self.now,
            sleep=self.sleep,
        )


class PlaybackTests(unittest.TestCase):
    def test_uses_source_clock(self):
        d = Driver()
        t = (0, 4_800_000, 10_000_000, 14_980_000)
        result = d.run(t)
        self.assertEqual(result.offsets_ns, t)
        self.assertTrue(d.confirmed)
        self.assertFalse(d.cancelled)

    def test_no_stale_burst(self):
        d = Driver()
        d.stall = 11_000_000
        result = d.run()
        self.assertEqual(result.indices, (0, 2, 3, 4))
        self.assertEqual(result.offsets_ns[-1], 20_000_000)

    def test_cancel_when_stalled_or_lost(self):
        for attr, value in [
            ("stall", 16_000_000),
            ("error", True),
            ("now", 20_000_000),
        ]:
            d = Driver()
            setattr(d, attr, value)
            with self.assertRaises(ReplayInterrupted):
                d.run()
            self.assertTrue(d.cancelled)
            self.assertFalse(d.confirmed)

    def test_cancel_when_bad_source_or_result_lost(self):
        d = Driver()
        with self.assertRaises(ValueError):
            d.run([0, 5, 5])
        self.assertTrue(d.cancelled)
        self.assertFalse(d.sent)
        d = Driver()
        d.finished = lambda: False
        with self.assertRaisesRegex(ReplayInterrupted, "result overdue"):
            d.run()
        self.assertTrue(d.cancelled)
        self.assertFalse(d.confirmed)
