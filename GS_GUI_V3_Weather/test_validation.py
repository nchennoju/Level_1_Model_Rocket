import csv
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from main import QApplication, Console
from test_overlay import REF
from streaming import decode
from validation import Comparison, predictions


class Review(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_partial(self):
        rows = [decode(dict(ts=100+i, alt_m=h)) for i,h in enumerate([1,9,11,6,1,500])]
        r = Comparison(REF, rows)
        self.assertEqual(r.valid.sum(), 5)
        self.assertAlmostEqual(r.stats[0][1], 1)
        self.assertIsNone(r.stats[1][1])
        self.assertIsNone(r.delivery)
        self.assertEqual(r.summary[0][1:], (11, 10))
        with TemporaryDirectory() as d:
            path = Path(d) / "review.csv"
            r.save(path)
            with path.open() as f:
                self.assertEqual(list(csv.reader(f))[-1][2:], ["", "", ""])

    def test_forecast(self):
        frames = [dict(received=t, t=[0,10], h=[0,100]) for t in (0,1,6)]
        t, err = predictions(frames, np.array([0,5.2,7,11]), np.array([0,54,80,0]))
        np.testing.assert_allclose(t, [5.2])
        np.testing.assert_allclose(err, [2])

    def test_recovery(self):
        w = Console()
        self.addCleanup(w.close)
        a = w.attitude
        a.resize(340,500)
        a.playback(REF, 2.5)
        self.assertIn("Line stretch", a.mode)
        a.playback(REF, 2.95)
        self.assertIn("Inflating", a.mode)
        a.playback(REF, 3.9)
        before = a.grab().toImage()
        a.playback(REF, 4)
        self.assertIn("Touchdown", a.mode)
        self.assertNotEqual(before, a.grab().toImage())
        a.playback(REF, 3.9)
        self.assertEqual(before, a.grab().toImage())
        a.show_state(4, "PARACHUTE", 1.5, (15, 55, 120))
        self.assertTrue(a.measured)
        self.assertEqual(a.angles, (15,55,120))

    def test_archived_comparison(self):
        w = Console()
        self.addCleanup(w.close)
        with TemporaryDirectory() as d:
            w.library.folder = Path(d)
            o = w.overlay
            o.reference(REF, baseline=REF)
            o.demo()
            o.toggle()
            o.jump(10000)
            w.go_library()
            w.library.save(True)
            current = o.track
            w.library.validate.click()
            panel = w.validation
            self.assertIs(w.tabs.currentWidget(), panel)
            self.assertIs(o.track, current)
            self.assertEqual(panel.mode.count(), 3)
            panel.mode.setCurrentIndex(2)
            np.testing.assert_allclose(panel.result.stats[0][1], o.truth.rmse[0,-1])
            panel.events.setCurrentRow(0)
            panel.detail.setCurrentIndex(2)
            self.assertIn("No matching", panel.status.text())
            panel.active()
            self.assertEqual(panel.name, "Active snapshot")
