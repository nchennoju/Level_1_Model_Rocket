import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from main import Console, QApplication
from test_overlay import REF
from streaming import decode
from trajectory import GRAY, GOLD, PINK
import numpy as np


class Views(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.w = Console()
        self.addCleanup(self.w.close)

    def test_timing_and_color(self):
        w = self.w
        ref = dict(REF, peak=10)
        day = dict(ref, h=[0, 9, 11, 6, 0])
        w.playback.reset((ref, day))
        w.path_view.reset()
        self.assertEqual(w.attitude.phase, "PRELAUNCH")
        w.playback.slider.setValue(1000)
        self.assertEqual(w.attitude.phase, "BOOST")
        w.playback.slider.setValue(2000)
        curve = w.path_view.fit2.getData()[1].copy()
        day["h"][3] = 60
        w.playback.slider.setValue(0)
        w.playback.slider.setValue(2000)
        np.testing.assert_allclose(curve, w.path_view.fit2.getData()[1])
        for item, color in [(w.base, GRAY), (w.day, GOLD), (w.path_view.fit2, PINK)]:
            self.assertEqual(item.opts["pen"].color().name(), color)
        w.playback.slider.setValue(3200)
        self.assertEqual(w.attitude.phase, "PARACHUTE")
        w.playback.slider.setValue(0)
        self.assertIsNone(w.path_view.fit2.getData()[0])
        self.assertEqual(w.attitude.phase, "PRELAUNCH")

    def test_dual_reference(self):
        o = self.w.overlay
        o.reference(dict(REF, h=[0, 10, 12, 5, 0]), "Sample", baseline=REF)
        o.reset(o.pending, "CSV")
        o.track.add(decode(dict(ts=0, alt_m=0, roll=10, pitch=80, yaw=20)))
        o.redraw()
        self.assertEqual(o.attitude.angles, (10, 80, 20))
        self.assertEqual(o.primary[0].getData()[1][1], 10)
        self.assertEqual(o.base_alt.getData()[1][1], 8)
        self.assertIsNotNone(o.base_map.getData()[0])
        o.reference(REF)
        o.reset(o.pending, "CSV")
        self.assertIsNone(o.base_map.getData()[0])
        self.assertEqual(o.primary[0].opts["pen"].color().name(), GRAY)
