import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import numpy as np
from altitude_display import AltitudeDisplay
from main import Console, QApplication
from streaming import decode, read_session
from test_overlay import REF


class AltitudeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_noise_causality_and_gap(self):
        a = AltitudeDisplay()
        pts = [(i/10, 0, 0, 10 + (-1)**i) for i in range(80)]
        prefix = a.update(pts[:30]).copy()
        filtered = a.update(pts)
        self.assertLess(np.std(filtered[20:]), .5)
        self.assertEqual(prefix, filtered[:30])
        pts.append((12, 0, 0, 30))
        self.assertEqual(a.update(pts)[-1], 30)
        self.assertEqual(len(a.update(pts)), len(pts))

    def test_serial_display(self):
        w = Console()
        self.addCleanup(w.close)
        o = w.overlay
        o.reference(REF)
        o.reset(o.pending, "SERIAL")
        o.buffer = b""
        o.feed(b'{"ts":0,"alt_m":0}\n{"ts":0.17,"alt_m":3}\n{"ts":0.31,"alt_m":0}\n')
        o.redraw()
        o.altitude_mode.setCurrentIndex(1)
        self.assertNotEqual(o.primary[1].getData()[1][-1], 0)
        self.assertEqual(o.track.points[-1][-1], 0)
        self.assertIn("Raw", o.raw_readout.text())

    def test_switch_and_seek(self):
        w = Console()
        self.addCleanup(w.close)
        o = w.overlay
        o.reference(REF)
        rows = [decode(dict(ts=i/10, alt_m=10+(-1)**i, east_m=i, north_m=2)) for i in range(31)]
        o.start(o.pending, rows, "CSV")
        o.toggle()
        o.jump(6000)
        raw = o.primary[1].getData()[1].copy()
        pred = o.primary[2].getData()[1].copy()
        o.altitude_mode.setCurrentIndex(2)
        smooth = o.primary[1].getData()[1].copy()
        self.assertFalse(np.allclose(smooth, raw))
        np.testing.assert_array_equal(o.raw_alt.getData()[1], raw)
        np.testing.assert_array_equal(o.primary[2].getData()[1], pred)
        doc = o.session_document()
        self.assertEqual([r["alt_m"] for r in doc["samples"]], raw.tolist())
        o.jump(0)
        o.jump(6000)
        np.testing.assert_allclose(o.primary[1].getData()[1], smooth)
        settings = w.library.view()
        o.altitude_mode.setCurrentIndex(0)
        np.testing.assert_array_equal(o.primary[1].getData()[1], raw)
        self.assertIsNone(o.raw_alt.getData()[0])
        w.library.restore_view(settings)
        self.assertEqual(o.altitude_mode.currentIndex(), 2)
        o.altitude_mode.setCurrentIndex(0)
        ref, samples = read_session(doc)
        o.start(ref, samples, "SESSION")
        self.assertEqual(o.altitude_mode.currentIndex(), 2)
