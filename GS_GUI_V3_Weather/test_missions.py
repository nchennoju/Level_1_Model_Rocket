import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile
import missions
from main import QApplication, Console
from test_weather_day import sample
from test_overlay import REF
from streaming import generated


class Missions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.w = Console()
        self.addCleanup(self.w.close)
        self.w.auto.setChecked(False)
        self.lib = self.w.library
        self.lib.folder = self.dir / "one"
        self.w.go_library()
        self.lib.name.setText("Bounty · AM")
        self.lib.notes.setPlainText("Morning snapshot")

    def test_portable_plan(self):
        w = self.w
        w.motor.setCurrentIndex(1)
        w.settings.setCurrentIndex(0)
        w.display(sample(), "Offline snapshot")
        w.hours.setCurrentIndex(2)
        w.overlay.window.setValue(13)
        w.overlay.mc.setChecked(False)
        w.override_rod.setChecked(True)
        w.elevation.setValue(88)
        self.lib.plan.click()
        self.assertEqual(len(self.lib.entries), 1, self.lib.feedback.text())
        path = self.lib.entries[0][0]
        portable = self.dir / "other.mission"
        missions.transfer(path, portable)
        second = Console()
        self.addCleanup(second.close)
        second.auto.setChecked(False)
        lib = second.library
        lib.folder = self.dir / "two"
        self.assertTrue(lib.open_path(portable), lib.feedback.text())
        self.assertEqual(w.design.fingerprint, second.design.fingerprint)
        self.assertEqual(second.motor.currentData(), w.motor.currentData())
        self.assertEqual(second.hours.currentData(), w.hours.currentData())
        self.assertEqual(second.request["rod"], w.request["rod"])
        self.assertEqual(second.overlay.window.value(), 13)
        self.assertFalse(second.overlay.mc.isChecked())
        self.assertFalse(second.live.isChecked())
        self.assertEqual(Path(second.path).parent, lib.folder)
        self.assertEqual(second.settings.currentData(), 0)
        lib.refresh()
        lib.query.setText("morning BOUNTY")
        self.assertEqual(len(lib.visible), 1)
        lib.filter.setCurrentIndex(2)
        self.assertFalse(lib.visible)

    def test_original_plan_follows_archive(self):
        w = self.w
        o = w.overlay
        first = w.motor.currentData()
        o.reference(REF, "Demo", xml=w.design.xml)
        o.pending_context = self.lib.context()
        rows = list(generated(REF))
        o.start(o.pending, rows, "CSV")
        o.toggle()
        o.jump(7000)
        received = len(o.track.rows)
        w.motor.setCurrentIndex(1)
        self.lib.flight.click()
        self.assertEqual(len(self.lib.entries), 1, self.lib.feedback.text())
        path, meta = self.lib.entries[0]
        self.assertEqual(meta["count"], received)
        self.assertEqual(meta["plan"]["config"], first)
        self.assertTrue(self.lib.open_path(path), self.lib.feedback.text())
        self.assertEqual(o.queue, rows[:received])
        self.assertFalse(o.timer.isActive())
        self.assertEqual(w.motor.currentData(), first)

    def test_bad_import_and_repeat_save(self):
        self.lib.save(False)
        self.lib.save(False)
        self.assertEqual(len(self.lib.entries), 2)
        original = self.w.request.copy()
        bad = self.dir / "bad.mission"
        with ZipFile(self.lib.entries[0][0]) as z, ZipFile(bad, "w") as out:
            out.writestr("manifest.json", z.read("manifest.json"))
            out.writestr("rocket.ork", b"broken")
        self.assertFalse(self.lib.open_path(bad))
        self.assertEqual(self.w.request, original)
        self.assertEqual(len(list(self.lib.folder.glob("*.mission"))), 2)

    def test_no_model_recording(self):
        o = self.w.overlay
        o.reference(REF)
        o.demo()
        o.toggle()
        o.jump(10000)
        self.lib.save(True)
        path, meta = self.lib.entries[0]
        self.assertIsNone(meta["plan"])
        self.assertTrue(self.lib.open_path(path))
        self.assertTrue(o.queue)
        self.assertIsNotNone(o.truth)
        self.assertEqual(o.view.currentIndex(), 3)
        o.jump(10000)
        self.assertEqual(o.truth_alt.getData()[0][-1], o.truth.t[-1])
