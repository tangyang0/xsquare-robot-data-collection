import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from tests.test_desktop_motion import fixture
from xsquare_data.playback.source_clock import frames, play, FRAME, benchmark


class SourceClock(unittest.TestCase):
    def test_sleep_until_timestamp_including_gaps(self):
        now = [0]
        sent = []
        def wait(seconds):
            now[0] += round(seconds * 1e9)
        def send(packet):
            sent.append((now[0], packet))
            now[0] += 500000
        trace = [(0,b'a'),(5000000,b'b'),(25000000,b'c')]
        play(trace, send, lambda: now[0], wait)
        self.assertEqual(sent, trace)

    def test_exact_channel_order_and_alignment(self):
        with TemporaryDirectory() as d:
            folder = Path(d)
            fixture(folder)
            result = benchmark(folder)
            self.assertEqual(result["physical_commands"], 0)
            self.assertEqual(result["frames"], 26)
            packets = frames(folder)
            self.assertEqual(len(packets), 26)
            offset, packet = packets[1]
            self.assertEqual(offset, 20000000)
            self.assertEqual(FRAME.unpack(packet), (1, offset)+(.0006,)*7+(.0012,)*7)
            path = folder/'follower/right_gripper.csv'
            path.write_text(path.read_text().replace(',20000000,', ',20000001,'))
            with self.assertRaisesRegex(ValueError, 'Unsynchronised'):
                frames(folder)
