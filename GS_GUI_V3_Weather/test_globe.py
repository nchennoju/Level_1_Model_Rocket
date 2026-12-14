import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import unittest
from urllib.error import HTTPError
from urllib.request import ProxyHandler, build_opener

import numpy as np

from earth_assets import Assets
from globe import coordinates, pieces, points
from main import Console, QApplication
from test_overlay import REF


class Earth(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_offline_assets(self):
        server = Assets()
        self.addCleanup(server.close)
        client = build_opener(ProxyHandler({}))
        with client.open(server.url, timeout=5) as r:
            html = r.read().decode()
            self.assertNotIn("https://", html)
            self.assertIn("connect-src 'self' blob:", html)
        for name in (
            "Cesium.js",
            "Widgets/widgets.css",
            "Assets/Textures/NaturalEarthII/0/0/0.jpg",
        ):
            with client.open(server.url + name, timeout=5) as r:
                self.assertTrue(r.read())
        with self.assertRaises(HTTPError):
            client.open(server.url + "../main.py", timeout=5)

    def test_gaps(self):
        self.assertIsNone(coordinates((91, 0)))
        self.assertIsNone(coordinates((np.nan, 26)))
        path = np.array([[0, 1, np.nan, 3, 4]] * 3)
        self.assertEqual([len(s) for s in pieces(path)], [2, 2])
        self.assertEqual(points(path), [])

    def test_origin_and_switching(self):
        w = Console()
        self.addCleanup(w.close)
        g = w.path_view.globe
        g.present(REF)
        self.assertIsNone(g.frame)
        ref = dict(REF, site=[10, 20])
        g.present(ref, REF, marker=(0, 0, 0))
        self.assertEqual(g.site, (10, 20))
        self.assertTrue(g.fixed["gray"] and g.fixed["yellow"])
        g.present(ref, origin=(30, 40))
        self.assertEqual(g.site, (30, 40))
        g.mode.setCurrentIndex(1)
        self.assertIs(g.stack.currentWidget(), g.local)
        g.present(None)
        self.assertIsNone(g.frame)
