import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from main import Console, QApplication
from streaming import Track, decode, generated, read_file

REF = {
    "t": [0, 1, 2, 3, 4],
    "x": [0, 1, 2, 3, 4],
    "y": [0, 0, 0, 0, 0],
    "h": [0, 8, 10, 5, 0],
    "events": [
        [0, "LIFTOFF", ""],
        [2.4, "RECOVERY_DEVICE_DEPLOYMENT", "Parachute"],
        [4, "GROUND_HIT", ""],
    ],
}


class Overlay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.w = Console()
        self.addCleanup(self.w.close)
        self.o = self.w.overlay
        self.o.reference(REF, "Test")

    def test_serial(self):
        o = self.o
        o.reset(o.pending, "SERIAL")
        o.buffer = b""
        o.feed(b'bad\n{"ts":8,"alt_m":2,"spd_mps":88,"lat":0,"lon":0}\n{"ts":')
        o.feed(b'9,"alt_m":5}\n{"ts":9,"alt_m":9}\n{"ts":10,"alt_m":8}\n')
        self.assertEqual(o.invalid, 2)
        self.assertAlmostEqual(o.track.state(5)["vz"], 3)
        self.assertIsNone(o.track.state(5)["x"])
        o.feed(b'{"ts":13,"alt_m":7,"event":"MAIN DEPLOYED"}\n')
        self.assertEqual(o.track.recovery, 5)
        self.assertIsNone(o.track.estimate(5, 20))
        self.assertIn("Gap", o.track.events[-1][1])
        o.tick()
        self.assertIsNone(o.primary[2].getData()[0])

    def test_csv_session(self):
        o = self.o
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "run.csv"
            p.write_text("time,alt_rel_m,roll_raw\n-1,0,12\n0,8,14\n1,9,19\n2,4,16\n")
            ref, rows = read_file(p)
            self.assertIsNone(ref)
            o.start(o.pending, rows, "CSV")
            o.toggle()
            o.jump(7000)
            self.assertEqual(len(o.track.rows), 3)
            for i in range(3):
                o.view.setCurrentIndex(i)
                self.assertIsNotNone(o.channels[0].getData()[0])
            o.window.setValue(7)
            o.engine.frame = {
                "t": [2.2, 3, 4],
                "h": [8, 5, 0],
                "x": [1, 2, 3],
                "y": [2, 2, 2],
                "sample": 2,
            }
            o.redraw()
            self.assertIn("OR", o.method.text())
            q = str(p.with_suffix(".json"))
            with patch("live.QFileDialog.getSaveFileName", return_value=(q, "")):
                o.export()
            o.reference()
            o.window.setValue(3)
            with patch("live.QFileDialog.getOpenFileName", return_value=(q, "")):
                o.open_file()
            o.toggle()
            o.jump(10000)
            self.assertEqual(o.window.value(), 7)
            self.assertEqual(o.track.rows, rows[:3])
            self.assertIn("OR", o.method.text())
            o.jump(0)
            self.assertEqual(len(o.track.rows), 1)
            self.assertFalse(o.frames)
            self.assertIsNone(o.primary[2].getData()[0])

    def test_future_independence(self):
        o = self.o
        outputs = []
        for change in (0, 500):
            rows = list(generated(REF))
            for r in rows[19:]:
                r["alt_m"] += change
            o.start(o.pending, rows, "REHEARSAL")
            o.toggle()
            o.jump(4000)
            outputs.append(o.primary[2].getData()[1].copy())
            self.assertIsNone(o.track.recovery)
            self.assertLessEqual(len(o.track.rows), 18)
        np.testing.assert_allclose(*outputs)
        o.jump(8500)
        self.assertIsNotNone(o.track.recovery)
        o.jump(10000)
        self.assertIsNone(o.primary[2].getData()[0])

    def test_stale_and_invalid(self):
        track = Track(REF)
        for value in [float("inf"), float("nan"), None]:
            with self.assertRaises(ValueError):
                decode({"ts": 1, "alt_m": value})
        for t in range(3):
            track.add(
                decode(
                    {
                        "ts": t,
                        "alt_m": t,
                        "lat": 10,
                        "lon": 179.999 if t == 0 else -179.999,
                    }
                )
            )
        self.assertLess(abs(track.points[-1][1]), 300)
        self.assertEqual(track.phase, "Unknown")

    @unittest.skipUnless(os.environ.get("TEST_OPENROCKET"), "installed engine")
    def test_conditioned_worker(self):
        import subprocess
        import sys

        from main import HERE

        inputs = [dict(self.w.request, stream=True)] + [
            {"t": 4.0, "h": h, "vz": 70.0, "recovery": False} for h in (400, 450)
        ]
        p = subprocess.run(
            [sys.executable, "-B", str(HERE / "engine.py")],
            input="".join(json.dumps(v) + "\n" for v in inputs).encode(),
            timeout=40,
            capture_output=True,
            check=True,
        )
        frames = [
            json.loads(line.split(b"@@FRAME@@")[1])
            for line in p.stdout.splitlines()
            if b"@@FRAME@@" in line
        ]
        self.assertEqual(len(frames), 2)
        self.assertGreater(frames[1]["h"][0] - frames[0]["h"][0], 40)
        self.assertTrue(all(min(f["t"]) > 4 for f in frames))
