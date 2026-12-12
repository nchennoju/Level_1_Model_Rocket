"""Run with .venv/Scripts/python -m unittest -v. No network or devices required."""
import math
import tempfile
from pathlib import Path
import unittest

from PySide6.QtCore import QSettings
from PySide6.QtTest import QTest
from main import Console, application
from telemetry import demo_run, demo_overlay, decode, export_run, read_run, smooth
from library import archive, catalog, restore, Library


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = application()

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)
        self.pref = QSettings(str(self.path/'settings.ini'), QSettings.IniFormat)

    def test_demo(self):
        sim,rows = demo_run({'seed':42})
        self.assertEqual(len(rows),481)
        self.assertEqual(rows[-1].alt_m,0)
        self.assertEqual(demo_overlay(sim,480,2,5),([],[]))
        future,fit = demo_overlay(sim,40,2,5)
        self.assertLessEqual(future[-1][0]-rows[40].ts,20)
        self.assertLessEqual(fit[-1][0]-rows[40].ts,3)
        self.assertEqual(demo_overlay(None,40,2,5),([],[]))

    def test_csv_serial_and_filter(self):
        rows = [decode({'ts':i/20,'yawNav':y,'alt_m_raw':i,'demo_time':7,'N':3,'E':4})
                for i,y in enumerate([359,1])]
        self.assertIsNone(rows[0].demo_time)
        self.assertEqual(rows[0].spd_mps,5)
        self.assertGreater(smooth(rows,'Balanced')[1].yaw,359)
        self.assertEqual(rows[1].yaw,1)
        file = self.path/'run.csv'
        export_run(file,rows)
        loaded = read_run(file)
        self.assertEqual(loaded[1].alt_m,1)
        self.assertTrue(math.isnan(loaded[0].lat))
        file.write_text('anything,else\n1,2')
        with self.assertRaises(ValueError):
            read_run(file)

    def test_archive(self):
        db = self.path/'database.sqlite3'
        _,rows = demo_run({})
        archive('demo','Simulation',rows,[(18,'test')],db)
        key = catalog(db)[0][0]
        restored,events = restore(key,db)
        self.assertEqual(restored[180].alt_m,rows[180].alt_m)
        self.assertIsNone(restored[180].demo_time)
        self.assertEqual(events[0][0],18)

    def test_console(self):
        w = Console(True,self.pref)
        self.addCleanup(w.close)
        from PySide6.QtWidgets import QToolBar
        names = [bar.objectName() for bar in w.findChildren(QToolBar)]
        self.assertEqual(len(set(names)),3)
        self.assertNotIn('', names)
        w.resize(1280,800)
        w.show()
        w.play.click()
        QTest.qWait(400)
        w.pause()
        self.assertGreater(w.index,0)
        w.seek(175)
        w.bookmark()
        w.rewind()
        w.jump_event(w.log.item(w.log.count()-1))
        self.assertEqual(w.index,175)
        self.assertGreater(len(w.earth.pink),0)
        w.plus.click()
        self.assertEqual(len(w.traces),3)
        w.level.setCurrentText('Strong')
        w.toggle_focus()
        self.assertTrue(all(d.isHidden() for d in w.docks))
        w.toggle_focus()
        w.docks[0].setFloating(True)
        w.reset_layout()
        self.assertFalse(w.docks[0].isFloating())
        w.load(w.rows, 'REPLAY')
        w.seek(240)
        self.assertFalse(w.earth.pink or w.earth.future)
        self.assertEqual(w.body.angles[0], w.display[240].roll)
        summary = Library(w,w.rows,[],w.source.text())
        self.assertEqual(summary.tabs.count(),2)
        w.close()
        v = Console(True,self.pref)
        self.addCleanup(v.close)
        self.assertEqual(len(v.traces),3)
        self.assertEqual(v.level.currentText(),'Strong')

    def test_serial_buffer(self):
        w = Console(True,self.pref)
        self.addCleanup(w.close)
        w.load([],'SERIAL')
        class Device:
            def readAll(self):
                return b'bad\n{"alt_m":12,"roll":1,"demo_time":9}\n'
        w.port = Device()
        w.serial_buffer = bytearray()
        w.bad_lines = 0
        try:
            w.receive()
            w.tick()
            self.assertEqual(w.bad_lines,1)
            self.assertEqual(w.rows[0].alt_m,12)
            self.assertFalse(w.earth.simulated)
            self.assertFalse(w.earth.points)
        finally:
            w.port = None
            w.unsaved = False

    def test_staged_demo(self):
        sim, rows = demo_run(dict(staged=True,seed=42))
        for index, name in ((0,'PRELAUNCH'),(1,'BOOST'),(79,'BOOST'),(80,'COAST'),(239,'COAST'),
                            (240,'PARACHUTE'),(479,'PARACHUTE'),(480,'LANDED')):
            t = rows[index].ts
            self.assertEqual(sim.phase_label(t), name)
            yellow,pink = demo_overlay(sim,index,2,5)
            if index==480:
                self.assertEqual((yellow,pink),([],[]))
                continue
            for line,span in ((yellow,20),(pink,3)):
                self.assertGreaterEqual(len(line),2)
                self.assertAlmostEqual(line[-1][0],min(t+span,24))
            self.assertEqual(pink[0],sim.scene(t))
        self.assertEqual(demo_overlay(None,100,2,5),([],[]))

    def test_staged_preview_control(self):
        w = Console(True,self.pref)
        self.addCleanup(w.close)
        w.show()
        w.seek(100)
        self.assertEqual(w.body.phase, 'COAST')
        w.preview_range.setValue(0)
        self.assertFalse(w.earth.pink)
        self.assertTrue(w.earth.future)
        w.preview_range.setValue(72)
        self.assertAlmostEqual(w.traces[0].fit.getData()[0][-1],12.2)
        w.preview_range.setValue(240)
        for index in (0,79,80,239,240,300,479):
            w.seek(index)
            self.assertEqual(w.earth.pink[-1][2],0)
            self.assertAlmostEqual(w.traces[0].fit.getData()[0][-1],24)
        w.seek(480)
        self.assertFalse(w.earth.pink)
        w.load(w.rows,'REPLAY')
        self.assertTrue(w.preview_bar.isHidden())
        self.assertIsNone(w.body.demo_time)
        self.assertFalse(w.earth.pink)
        w.close()
        restored = Console(True,self.pref)
        self.addCleanup(restored.close)
        self.assertEqual(restored.preview_range.value(),240)

    def test_demo_attitude_timeline(self):
        from unittest.mock import patch
        w = Console(True,self.pref)
        self.addCleanup(w.close)
        with patch.object(w.body,'_flame') as flame, patch.object(w.body,'_canopy') as canopy:
            for index,expected in [(0,(0,0)),(1,(1,0)),(66,(1,0)),(80,(0,0)),(242,(0,1)),(410,(0,1)),
                                   (480,(0,0)),(10,(1,0)),(0,(0,0))]:
                w.seek(index)
                flame.reset_mock()
                canopy.reset_mock()
                w.body.grab()
                self.assertEqual((flame.call_count,canopy.call_count),expected)
