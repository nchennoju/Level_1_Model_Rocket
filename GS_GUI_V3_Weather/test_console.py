import gzip
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import zipfile

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from main import QApplication, Console, HERE
from project import read_project
import weather


def fixture():
    values = {'time':['2026-06-01T14:00','2026-06-01T15:00']}
    units = dict(zip(weather.SURFACE,['°C','%','hPa','m/s','°']))
    for level in weather.LEVELS:
        for k,u in zip(weather.PROFILE,['m','m/s','°']):
            units[f'{k}_{level}hPa'] = u
    for k in units:
        values[k] = [0,1]
    values['geopotential_height_1000hPa'] = [-100,-90]
    values['wind_speed_950hPa'][0] = None
    return {'hourly':values,'hourly_units':units,'utc_offset_seconds':0,'elevation':0}


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_bounty(self):
        path = HERE.parent/'Bounty.ork'
        before = path.read_bytes()
        _,runs = read_project(path)
        self.assertEqual([(r.motors,r.altitude,r.points) for r in runs],
                         [('H135W',644.76,0),('H182',600.19,0)])
        self.assertEqual(path.read_bytes(),before)

    def test_project_formats_and_unknowns(self):
        xml = b'<openrocket><rocket/><simulations><simulation><flightdata maxaltitude="nan"><databranch><datapoint/></databranch></flightdata></simulation></simulations></openrocket>'
        with TemporaryDirectory() as folder:
            f = Path(folder)/'test.ork'
            for data in (xml,gzip.compress(xml)):
                f.write_bytes(data)
                r = read_project(f)[1][0]
                self.assertIsNone(r.altitude)
                self.assertIsNone(r.site)
                self.assertEqual(r.points,1)
                self.assertEqual(r.motors,'Unassigned')
            f.write_bytes(b'<!DOCTYPE test><openrocket><rocket/></openrocket>')
            with self.assertRaises(ValueError):
                read_project(f)
            with zipfile.ZipFile(f,'w') as z:
                z.writestr('other.xml',xml)
            with self.assertRaises(ValueError):
                read_project(f)

    def test_site_and_summary(self):
        w = Console()
        w.inventory.setCurrentCell(1,0)
        self.assertEqual(w.stats[0].text(),'600.19 m')
        w.project_site()
        self.assertEqual(w.coordinates(),w.runs[1].site)
        self.assertIsNone(w.reply)
        w.lat.setText('nan')
        w.download()
        self.assertIsNone(w.reply)
        w.close()

    def test_snapshot(self):
        s = weather.parse(json.dumps(fixture()),(0,0))
        self.assertEqual(weather.parse(json.dumps(s))['data'],s['data'])
        rows = weather.profile(s,0)
        self.assertFalse(any(r[0]==1000 for r in rows))
        self.assertIsNone(next(r for r in rows if r[0]==950)[2])
        w = Console()
        w.display(s,'Offline')
        self.assertEqual(w.surface[0].text(),'0.0 °C')
        w.hours.setCurrentIndex(1)
        self.assertEqual(w.surface[0].text(),'1.0 °C')
        w.lat.setText('32')
        self.assertIsNone(w.snapshot)
        self.assertEqual(w.profile.rowCount(),0)
        w.close()

    def test_reject_bad_weather(self):
        for key,value in [('wind_speed_10m',[1]),('temperature_2m',[1,float('inf')]),
                          ('time',['2025-01-01T01:00']*2)]:
            d = fixture()
            d['hourly'][key] = value
            with self.assertRaises(ValueError):
                weather.parse(json.dumps(d),(0,0))
        d = fixture()
        d['hourly_units']['wind_speed_10m'] = 'km/h'
        with self.assertRaises(ValueError):
            weather.parse(json.dumps(d),(0,0))


if __name__ == '__main__':
    unittest.main()
