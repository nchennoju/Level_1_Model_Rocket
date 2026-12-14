import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from dispersion import cloud, clip_path, rehearsal
from live import Live
from main import QApplication
from test_overlay import REF


class Spread(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_zero_and_percentile(self):
        pred = (
            np.array([2.0, 4.0, 6.0]),
            np.array([[0.0, 1.0, 2.0], [1.0, 2.0, 3.0], [2.0, 1.0, 0.0]]),
        )
        self.assertEqual(cloud(pred, 2, 0, 0, 0)[2], 0.0)
        points, center, radius = cloud(pred, 10, 1.0, 0.25, 3)
        self.assertEqual(points.shape, (500, 2))
        self.assertGreaterEqual(
            np.mean(np.linalg.norm(points - center, axis=1) <= radius), 0.9
        )
        self.assertTrue(radius > cloud(pred, 10, 0.1, 0.05, 1)[2])
        times, path = clip_path(pred, 1)
        self.assertEqual(times[-1], 3.0)
        np.testing.assert_allclose(path[:, -1], [0.5, 1.5, 1.5])
        pred[1][0, -1] = np.nan
        self.assertIsNone(cloud(pred, 10, 1.0, 0.25, 3))

    def test_gust_reproducibility(self):
        def run(seed):
            return list(rehearsal(REF, seed, 1.0, 0.25, 2.0))

        self.assertEqual(run(7), run(7))
        self.assertNotEqual(run(7)[-1]["east_m"], run(8)[-1]["east_m"])

    def test_controls_and_session(self):
        o = Live()
        self.addCleanup(o.halt)
        o.reference(REF, "Synthetic")
        o.demo()
        o.toggle()
        o.jump(3900)
        o.horizon.setValue(1)
        o.plan.setChecked(True)
        t = o.primary[2].getData()[0]
        self.assertAlmostEqual(t[-1] - t[0], 1)
        self.assertEqual(len(o.scatter.getData()[0]), 500)
        o.landing.setChecked(True)
        self.assertIn("Ground", o.radius.text())
        x = o.circle.getData()[0].copy()
        with tempfile.TemporaryDirectory() as directory:
            name = str(Path(directory) / "replay.json")
            with patch("live.QFileDialog.getSaveFileName", return_value=(name, "")):
                o.export()
            saved = json.loads(Path(name).read_text())
            self.assertEqual(saved["dispersion"]["seed"], o.seed)
            o.mc.setChecked(False)
            self.assertIsNone(o.circle.getData()[0])
            with patch("live.QFileDialog.getOpenFileName", return_value=(name, "")):
                o.open_file()
            o.toggle()
            o.jump(10000)
            np.testing.assert_allclose(o.circle.getData()[0], x)
        o.correct.setChecked(False)
        self.assertIsNone(o.circle.getData()[0])
        self.assertIsNone(o.primary[2].getData()[0])
        o.jump(0)
        self.assertIsNone(o.scatter.getData()[0])
