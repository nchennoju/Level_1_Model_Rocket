import os
import unittest
import json
import subprocess
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from main import QApplication, Console, HERE
from project import read_design


class Models(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.file = Path(self.temp.name) / "Design only.ork"
        root = ET.fromstring(read_design(HERE.parent / "Bounty.ork").xml)
        root.remove(root.find("simulations"))
        self.file.write_bytes(ET.tostring(root, encoding="utf-8", xml_declaration=True))
        self.w = Console()
        self.addCleanup(self.w.close)
        self.w.auto.setChecked(False)

    def test_motor_and_run_are_independent(self):
        w = self.w
        self.assertEqual(w.motor.count(), 2)
        first = w.request.copy()
        w.motor.setCurrentIndex(1)
        self.assertEqual(w.request["index"], first["index"])
        self.assertNotEqual(w.request["config"], first["config"])
        self.assertNotIn("values", w.request)
        w.settings.setCurrentIndex(1)
        self.assertEqual(w.request["index"], 1)
        self.assertEqual(w.request["config"], w.runs[1].config)

    def test_no_saved_run(self):
        w = self.w
        w.load(self.file, simulate=True)
        self.assertEqual(w.tabs.currentIndex(), 2)
        self.assertEqual(w.inventory.rowCount(), 0)
        self.assertEqual(w.motor.count(), 2)
        w.motor.setCurrentIndex(1)
        self.assertTrue(w.go.isEnabled())
        self.assertIsNone(w.request["index"])
        self.assertEqual(w.request["config"], w.motor.itemData(1))
        self.file.write_text("<openrocket><rocket/></openrocket>")
        w.reload_button.click()
        self.assertEqual(w.motor.count(), 0)
        self.assertFalse(w.go.isEnabled())
        self.assertIsNone(w.request)

    @unittest.skipUnless(os.environ.get("TEST_OPENROCKET"), "installed engine")
    def test_design_only_engine(self):
        w = self.w
        original = self.file.read_bytes()
        w.load(self.file, simulate=True)

        def run():
            p = subprocess.run(
                [sys.executable, "-B", str(HERE / "engine.py")],
                input=json.dumps(w.request).encode(),
                capture_output=True,
                timeout=60,
                check=True,
            )
            return json.loads(p.stdout.rsplit(b"@@RESULT@@", 1)[-1].splitlines()[0])

        peaks = []
        for i in range(2):
            w.motor.setCurrentIndex(i)
            result = run()
            self.assertNotIn("error", result)
            self.assertEqual(result["config"], w.motor.itemData(i))
            self.assertIsNone(result["forecast"])
            peaks.append(result["reference"]["peak"])
        self.assertNotEqual(*peaks)
        self.assertEqual(original, self.file.read_bytes())
        self.file.write_bytes(original + b"\n")
        self.assertIn("changed", run()["error"])


if __name__ == "__main__":
    unittest.main()
