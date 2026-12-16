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

    def test_altitude_layers(self):
        snap = sample()
        d = snap["data"]
        d["elevation"] = 330
        for key, unit in weather.EXTRA.items():
            d["hourly_units"][key] = unit
            d["hourly"][key] = [None, None]
        d["hourly"].update(
            wind_speed_80m=[8, 9], wind_direction_80m=[360, 45],
            geopotential_height_950hPa=[410, 410],
            geopotential_height_900hPa=[800, 810],
            wind_speed_900hPa=[7, 0], wind_direction_900hPa=[220, None],
            temperature_900hPa=[8, 10], relative_humidity_900hPa=[60, 80],
        )
        weather.validate(snap)
        rows, winds = weather.layers(snap, -1)
        self.assertEqual(winds, [[10, 3, 270], [80, 8, 0], [470, 7, 220]])
        self.assertEqual(rows[0][:5], ("900 hPa", 470, 800, 8, 60))
        self.assertEqual(weather.layers(snap, 1)[1][-1], [480, 0, 0])
        w = Console()
        self.addCleanup(w.close)
        w.display(snap, "Offline")
        self.assertEqual(w.request["winds"], winds)
        w.hours.setCurrentIndex(2)
        self.assertEqual(w.request["winds"][1], [80, 9, 45])
        self.assertEqual(w.profile.item(0, 3).text(), "10.0")
        d["hourly_units"]["wind_speed_80m"] = "mph"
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
        snap = sample()
        snap["data"]["hourly"].update(
            geopotential_height_900hPa=[800, 900],
            wind_speed_900hPa=[3, 4], wind_direction_900hPa=[270, 270],
        )
        w.display(snap, "Offline snapshot")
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
            self.assertIn("wind", b["wind_summary"])
            if os.environ.get("TEST_MULTILEVEL"):
                self.assertIn("2 wind layers", b["wind_summary"])
            self.assertEqual(len(b["t"]), len(b["h"]))
            self.assertGreater(len(b["t"]), 10)
            w.playback.reset((a, b))
            w.playback.slider.setValue(1000)
            self.assertIn("001.00", w.playback.clock.text())
        self.assertEqual(path.read_bytes(), original)
        w.close()
