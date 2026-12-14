import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import math
import unittest
from unittest.mock import Mock

from engine import rod_options
from main import Console, QApplication


class RodControls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_override_and_restore(self):
        w = Console()
        self.addCleanup(w.close)
        w.auto.setChecked(False)
        original = w.request.copy()
        self.assertFalse(w.heading.isEnabled())
        w.override_rod.setChecked(True)
        w.elevation.setValue(87.5)
        w.heading.setValue(270)
        self.assertEqual(w.request["rod"], {"elevation": 87.5, "heading": 270})
        self.assertEqual(w.attitude.angles, (0, 87.5, 270))
        self.assertEqual(w.rod_info.text(), "W")
        w.override_rod.setChecked(False)
        self.assertEqual(w.request, original)

    def test_convention(self):
        o = Mock()
        o.getLaunchRodAngle.return_value = math.radians(2.5)
        o.getLaunchRodDirection.return_value = math.radians(270)
        o.getLaunchIntoWind.return_value = False
        rod = rod_options(o, {"elevation": 87.5, "heading": 270})
        self.assertEqual(rod["heading"], 270)
        o.setLaunchIntoWind.assert_called_once_with(False)
        o.setLaunchRodAngle.assert_called_once_with(math.radians(2.5))
        o.setLaunchRodDirection.assert_called_once_with(math.radians(270))
        o.reset_mock()
        o.getLaunchRodAngle.return_value = -math.radians(2.5)
        self.assertEqual(rod_options(o, None)["heading"], 90)
        o.setLaunchRodAngle.assert_not_called()
        with self.assertRaises(ValueError):
            rod_options(o, {"elevation": 95, "heading": 360})
