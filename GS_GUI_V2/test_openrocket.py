import gzip
from pathlib import Path
import tempfile
import unittest
import zipfile

from PySide6.QtTest import QTest
from openrocket_replay import QApplication, Replay, read_ork


class OrkTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.file = Path(temp.name)/'test.ork'
        self.data = b"""<openrocket version="1.4" creator="Test">
        <simulations><simulation><name>Example</name>
        <flightdata maxaltitude="10" flighttime="3"/></simulation>
        <simulation><name>Empty</name></simulation></simulations></openrocket>"""

    def test_containers(self):
        for content in (self.data, gzip.compress(self.data)):
            self.file.write_bytes(content)
            self.assertEqual(read_ork(self.file)[2][0],('Example','10','—','3',0))
        with zipfile.ZipFile(self.file,'w') as z:
            z.writestr('rocket.ork',self.data)
        before = self.file.read_bytes()
        self.assertEqual(read_ork(self.file)[2][1],('Empty','—','—','—',0))
        self.assertEqual(self.file.read_bytes(),before)

    def test_invalid(self):
        for bad in (b'<other/>', b'<!DOCTYPE test><openrocket/>'):
            self.file.write_bytes(bad)
            with self.assertRaises(ValueError):
                read_ork(self.file)
        with zipfile.ZipFile(self.file,'w') as z:
            z.writestr('not-a-project.xml',self.data)
        with self.assertRaises(ValueError):
            read_ork(self.file)

    def test_replay_and_summary(self):
        app = QApplication.instance() or QApplication([])
        w = Replay()
        self.addCleanup(w.close)
        self.file.write_bytes(self.data)
        w.load(self.file)
        self.assertEqual(w.grid.rowCount(),2)
        self.assertFalse(w.play.isEnabled())
        csv = self.file.with_suffix('.csv')
        csv.write_text('# Time (s),Altitude (m),Other\n0,0,1\n1,3,5\n2,1,6\n')
        w.load(csv)
        w.play.click()
        QTest.qWait(100)
        self.assertGreater(w.position,0)
        w.slider.setValue(50000)
        self.assertFalse(w.timer.isActive())
        self.assertAlmostEqual(w.position,1)
        w.channel.setCurrentIndex(1)
        self.assertIn('5.000',w.clock.text())
        w.load(self.file)
        self.assertEqual(w.tabs.currentIndex(),0)
        self.assertEqual(w.file_name.text(),csv.name)
        self.assertAlmostEqual(w.position,1)

    def test_exterior_and_orientation(self):
        app = QApplication.instance() or QApplication([])
        w = Replay()
        self.addCleanup(w.close)
        self.file.write_text('<openrocket><rocket><subcomponents><stage><subcomponents>'
                             '<bodytube><radius>0.1</radius><length>1</length></bodytube>'
                             '</subcomponents></stage></subcomponents></rocket></openrocket>')
        w.load(self.file)
        self.assertTrue(w.model.shell)
        self.assertFalse(w.model_play.isEnabled())
        csv = self.file.with_suffix('.csv')
        csv.write_text('Time (s),Roll (rad),Pitch (deg)\n0,0,0\n1,1,45\n2,0,0')
        w.load(csv)
        w.tabs.setCurrentIndex(2)
        w.model_slider.setValue(50000)
        self.assertAlmostEqual(w.model.angles[0],57.29578,places=4)
        self.assertEqual(w.model.angles[1:],(45,0))
        self.assertEqual(w.slider.value(),50000)
        w.follow.click()
        self.assertEqual(w.model.angles,(0,0,0))
