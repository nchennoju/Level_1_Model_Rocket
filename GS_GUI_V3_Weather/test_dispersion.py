import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from dispersion import cloud, clip_path, contours, rehearsal
from instruments_sim import profile, received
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

    def test_contour_coverage(self):
        pts = np.random.default_rng(8).normal(size=(500, 2)) @ [[6, 4], [0, 1]]
        center = np.array([33., 2.])
        rings = contours(pts + center, center)
        self.assertEqual(len(rings), 3)
        for ring, target in zip(rings, (250, 450, 475)):
            np.testing.assert_array_equal(ring[:, 0], ring[:, -1])
            a = np.diff(ring, axis=1)
            b = (pts + center)[:, :, None] - ring[:, :-1]
            cross = a[0] * b[:, 1] - a[1] * b[:, 0]
            inside = (cross >= -1e-9).all(axis=1) | (cross <= 1e-9).all(axis=1)
            self.assertLessEqual(abs(inside.sum() - target), 2)
        self.assertEqual(contours(np.zeros((500, 2)), np.zeros(2)), [])
        for ring in contours(np.column_stack([pts[:, 0], pts[:, 0]]), np.zeros(2)):
            np.testing.assert_allclose(ring[0], ring[1])

    def test_radio_and_sensors(self):
        rows = [dict(ts=i / 10, east_m=0, north_m=0, alt_m=0) for i in range(6000)]
        stats = {}
        clean = dict(loss=0, gps=0, drift=0, baro=0)
        self.assertEqual(list(received(rows, 3, clean, stats)), rows)
        noisy = list(received(rows, 3, dict(loss=0), stats))
        x = np.array([r["east_m"] for r in noisy])
        self.assertGreater(np.corrcoef(x[1:], x[:-1])[0, 1], .5)
        lossy = list(received(rows, 3, dict(loss=20, burst=5), stats))
        self.assertEqual(lossy[0], noisy[0])
        self.assertEqual(len(lossy), stats["sent"] - stats["dropped"])
        self.assertAlmostEqual(stats["dropped"] / len(rows), .2, delta=.05)
        self.assertGreater(max(np.diff([r["ts"] for r in lossy])), .6)
        by_time = {r["ts"]: r for r in noisy}
        self.assertTrue(all(by_time[r["ts"]] == r for r in lossy))
        with self.assertRaises(ValueError):
            profile(dict(loss=float("nan")))

    def test_ground_truth(self):
        from streaming import read_session
        from truth import Truth

        o = Live()
        self.addCleanup(o.halt)
        o.reference(REF)
        raw = []
        clean = dict(gps=0, baro=0, drift=0, loss=0)
        rows = list(rehearsal(REF, 45, 1, 1, 2, clean, truth=raw))
        np.testing.assert_array_equal(Truth(raw, rows).errors, 0)
        noisy = []
        list(rehearsal(REF, 45, 1, 1, 2, dict(loss=30), truth=noisy))
        self.assertEqual(raw, noisy)
        # Drop the last half of the link and offset the remaining measurements.
        rows = [dict(r, east_m=r["east_m"] + 3, north_m=r["north_m"] + 4,
                     alt_m=r["alt_m"] - 2) for r in rows[:20]]
        o.start(o.pending, rows, "SIM LIVE", Truth(raw, rows))
        o.toggle()
        o.jump(7500)
        self.assertGreater(o.truth_alt.getData()[0][-1], rows[-1]["ts"])
        self.assertLessEqual(o.truth_alt.getData()[0][-1], o.clock)
        np.testing.assert_allclose(o.channels[0].getData()[1], -2)
        np.testing.assert_allclose(o.channels[1].getData()[1], 5)
        np.testing.assert_allclose(o.truth.rmse[:, -1], [2, 5])
        partial = o.session_document()
        self.assertLess(len(partial["truth"]), len(raw))
        o.jump(10000)
        doc = json.loads(json.dumps(o.session_document()))
        self.assertEqual(doc["truth"], raw)
        o.show_truth.setChecked(False)
        self.assertIsNone(o.truth_map.getData()[0])
        o.show_truth.setChecked(True)
        ref, samples = read_session(doc)
        o.start(ref, samples, "SESSION")
        o.toggle()
        o.jump(10000)
        self.assertNotIn("_truth", o.track.ref)
        np.testing.assert_allclose(o.truth_map.getData()[0].size, len(raw))
        o.jump(0)
        self.assertEqual(len(o.truth_alt.getData()[0]), 1)
        with self.assertRaises(ValueError):
            read_session(dict(doc, truth=raw[1:]))
        o.start(o.pending, rows, "CSV")
        self.assertIsNone(o.truth)
        self.assertIsNone(o.truth_alt.getData()[0])
        self.assertEqual(o.view.currentIndex(), 0)

    def test_gust_reproducibility(self):
        def run(seed):
            return list(rehearsal(REF, seed, 1.0, 0.25, 2.0))

        self.assertEqual(run(7), run(7))
        self.assertNotEqual(run(7)[-1]["east_m"], run(8)[-1]["east_m"])

    def test_controls_and_session(self):
        o = Live()
        self.addCleanup(o.halt)
        o.reference(REF, "Synthetic")
        o.sensor_fields["gps"].setValue(1.25)
        o.sensor_fields["loss"].setValue(0)
        o.demo()
        o.sensor_fields["gps"].setValue(4)
        o.toggle()
        o.jump(3900)
        o.horizon.setValue(1)
        o.plan.setChecked(True)
        t = o.primary[2].getData()[0]
        self.assertAlmostEqual(t[-1] - t[0], 1)
        self.assertEqual(len(o.scatter.getData()[0]), 500)
        o.landing.setChecked(True)
        self.assertIn("Ground", o.radius.text())
        self.assertTrue(all(len(c.getData()[0]) == 129 for c in o.outlines))
        x = o.circle.getData()[0].copy()
        with tempfile.TemporaryDirectory() as directory:
            name = str(Path(directory) / "replay.json")
            with patch("live.QFileDialog.getSaveFileName", return_value=(name, "")):
                o.export()
            saved = json.loads(Path(name).read_text())
            self.assertEqual(saved["dispersion"]["seed"], o.seed)
            o.mc.setChecked(False)
            self.assertTrue(all(c.getData()[0] is None for c in o.outlines))
            with patch("live.QFileDialog.getOpenFileName", return_value=(name, "")):
                o.open_file()
            o.toggle()
            o.jump(10000)
            self.assertEqual(o.sensor_settings()["gps"], 1.25)
            np.testing.assert_allclose(o.circle.getData()[0], x)
        o.correct.setChecked(False)
        self.assertIsNone(o.circle.getData()[0])
        self.assertIsNone(o.primary[2].getData()[0])
        o.jump(0)
        self.assertIsNone(o.scatter.getData()[0])
