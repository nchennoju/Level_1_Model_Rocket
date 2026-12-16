import os
import unittest
import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from main import QApplication, Console
from orientation import Orientation, quaternion
from streaming import decode, read_session
from test_overlay import REF


class AttitudeFilter(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_wrap_vertical_and_reset(self):
        for mode in (1, 2):
            f = Orientation(mode)
            f.step(0, (0, 0, 359), "measured")
            yaw = f.step(.1, (0, 0, 1), "measured")[2]
            self.assertLess(min(yaw, 360-yaw), 1)
            self.assertEqual(f.step(3, (2, 90, 7), "measured"), (2, 90, 7))
            q = f.step(3.1, (2, 90, 7), "measured")
            np.testing.assert_allclose(quaternion(q), quaternion((2, 90, 7)), atol=1e-7)
            self.assertEqual(f.step(3.2, (5, 77, 12), "path"), (5, 77, 12))

    def test_overlay(self):
        w = Console()
        self.addCleanup(w.close)
        o = w.overlay
        o.reference(REF)
        rows = [decode(dict(ts=i/10, alt_m=10, roll=i%2*20, pitch=45, yaw=i))
                for i in range(31)]
        o.start(o.pending, rows, "CSV")
        o.toggle()
        o.jump(5000)
        raw = o.attitude.angles
        self.assertEqual(raw, (20,45,15))
        modes = []
        for mode in (1, 2):
            o.attitude.filter.setCurrentIndex(mode)
            filtered = o.attitude.angles
            modes.append(filtered)
            self.assertTrue(0 < filtered[0] < 20)
            o.jump(10000)
            o.jump(5000)
            np.testing.assert_allclose(o.attitude.angles, filtered)
            self.assertEqual(o.track.rows[-1]["roll"], 20)
            self.assertEqual(o.altitude_mode.currentIndex(), 0)
        self.assertNotEqual(*modes)
        doc = o.session_document()
        o.attitude.filter.setCurrentIndex(0)
        self.assertEqual(o.attitude.angles, raw)
        o.start(*read_session(doc), "SESSION")
        self.assertEqual(o.attitude.filter.currentIndex(), 2)

    def test_playback_and_mission(self):
        w = Console()
        self.addCleanup(w.close)
        w.playback.reset((dict(REF, peak=10),))
        w.path_view.reset()
        w.playback.slider.setValue(3200)
        raw = w.attitude.angles
        w.attitude.filter.setCurrentIndex(1)
        smooth = w.attitude.angles
        self.assertNotEqual(raw, smooth)
        w.playback.slider.setValue(1000)
        w.playback.slider.setValue(3200)
        np.testing.assert_allclose(smooth, w.attitude.angles)
        w.overlay.attitude.filter.setCurrentIndex(2)
        settings = w.library.view()
        w.attitude.filter.setCurrentIndex(0)
        self.assertEqual(raw, w.attitude.angles)
        w.library.restore_view(settings)
        self.assertEqual(w.attitude.filter.currentIndex(), 1)
        self.assertEqual(w.overlay.attitude.filter.currentIndex(), 2)
