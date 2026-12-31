"""Check directory replay against the equivalent synthetic event stream."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent

class DemoTest(unittest.TestCase):
    def test_replay_and_stream(self):
        cli = [sys.executable, '-B', 'realtime.py']
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            out = Path(tmp) / 'track.csv'
            subprocess.run(cli + ['examples/walk', '--out', str(out)], cwd=ROOT, check=True)
            with out.open(newline='') as f:
                rows = list(csv.DictReader(f))
        with (ROOT / 'examples/stream.ndjson').open('rb') as source:
            stream = subprocess.run(cli + ['-'], cwd=ROOT, stdin=source,
                                    stdout=subprocess.PIPE, check=True)
        live = [json.loads(line) for line in stream.stdout.splitlines()]
        self.assertEqual(len(rows), 600)
        self.assertEqual(len(rows), len(live))
        self.assertTrue(any(x['speed_source'] == 'distance' for x in live))
        self.assertTrue(any(x['state'] == 2 for x in live))
        for row, item in zip(rows, live):
            for field in ('t', 'lat_deg', 'lon_deg', 'speed_mps', 'state'):
                self.assertAlmostEqual(float(row[field]), item[field], places=7)

if __name__ == '__main__':
    unittest.main()

