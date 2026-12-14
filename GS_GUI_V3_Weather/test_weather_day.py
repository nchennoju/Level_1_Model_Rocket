import json
import unittest
import os
from pathlib import Path
import subprocess
import sys
from test_console import fixture
from main import QApplication, Console, HERE
import weather


def sample():
    data = fixture()
    data["hourly_units"]["dew_point_2m"] = "°C"
    now = dict(zip(weather.LIVE, [20.0, 52.0, 1008.0, 3.0, 270.0, 10.0]))
    data["current"] = dict(now, time="2026-06-01T14:15")
    data["current_units"] = dict(data["hourly_units"])
    for key, value in now.items():
        data["hourly"][key] = [value, value + 1]
    return weather.parse(json.dumps(data), (40, -74))


class WeatherTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_current_and_legacy(self):
        snap = sample()
        self.assertEqual(weather.selection(snap, -1)["time"], "2026-06-01T14:15")
        self.assertEqual(weather.selection(snap, 1)["temperature_2m"], 21.0)
        old = weather.parse(json.dumps(fixture()), (0, 0))
        self.assertIsNone(weather.selection(old, 0)["dew_point_2m"])
        snap["data"]["current_units"]["surface_pressure"] = "Pa"
        with self.assertRaises(ValueError):
            weather.validate(snap)

    def test_air(self):
        v = weather.selection(sample(), -1)
        e = weather.environment(v)
        self.assertAlmostEqual(e["density"], 1.192, delta=0.002)
        v["relative_humidity_2m"] = 70
        self.assertEqual(e, weather.environment(v))
        v["dew_point_2m"] = None
        self.assertEqual(weather.environment(v)["moisture"], "RH")
        self.assertLess(weather.environment(v)["density"], e["density"])
        v["relative_humidity_2m"] = None
        with self.assertRaises(ValueError):
            weather.environment(v)

    def test_ui_invalidation(self):
        w = Console()
        w.display(sample(), "Offline snapshot")
        self.assertFalse(w.live.isEnabled())
        self.assertEqual(w.hours.count(), 3)
        w.tabs.setCurrentIndex(2)
        self.assertTrue(w.pending.isActive())
        w.hours.setCurrentIndex(2)
        self.assertEqual(w.request["values"]["temperature_2m"], 21)
        w.lat.setText("41")
        self.assertIsNone(w.request)
        self.assertFalse(w.pending.isActive())
        self.assertFalse(w.go.isEnabled())
        w.close()

    @unittest.skipUnless(os.environ.get("TEST_OPENROCKET"), "optional installed engine")
    def test_runtime(self):
        path = HERE.parent / "Bounty.ork"
        original = path.read_bytes()
        w = Console()
        w.display(sample(), "Offline snapshot")
        for i in (0, 1):
            w.inventory.setCurrentCell(i, 0)
            req = w.request
            p = subprocess.run(
                [sys.executable, "-B", str(HERE / "engine.py")],
                input=json.dumps(req).encode(),
                capture_output=True,
                timeout=60,
                check=True,
            )
            out = json.loads(p.stdout.rsplit(b"@@RESULT@@", 1)[-1].splitlines()[0])
            self.assertNotIn("error", out)
            a, b = out["reference"], out["forecast"]
            self.assertNotEqual(a["peak"], b["peak"])
            self.assertEqual(len(b["t"]), len(b["h"]))
            self.assertGreater(len(b["t"]), 10)
            w.playback.reset((a, b))
            w.playback.slider.setValue(1000)
            self.assertIn("001.00", w.playback.clock.text())
        self.assertEqual(path.read_bytes(), original)
        w.close()
