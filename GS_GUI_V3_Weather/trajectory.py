"""Side-by-side simulation playback. Coordinates are local east, north, up."""

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QSlider, QVBoxLayout, QWidget

from globe import Globe
from streaming import Track, decode

GRAY = "#a6b2c2"
GOLD = "#ffd166"
BLUE = "#49c5ff"
PINK = "#ff77b5"


def project(angle, xyz):
    x, y, h = xyz
    a = np.radians(angle)
    return x * np.cos(a) - y * np.sin(a), 0.94 * h + 0.34 * (
        x * np.sin(a) + y * np.cos(a)
    )


def xyz(curve):
    return np.asarray([curve[k] for k in ("x", "y", "h")])


def ground(chart, angle, length):
    if not hasattr(chart, "ground"):
        chart.ground = chart.plot(pen=pg.mkPen("#325068", width=1), connect="finite")
        chart.ground.setZValue(-5)
    if getattr(chart, "grid_key", None) == (angle, length):
        return
    chart.grid_key = (angle, length)
    g = np.linspace(-length, length, 9)
    line = []
    for offset in g:
        for x, y in [(g, np.full_like(g, offset)), (np.full_like(g, offset), g)]:
            line.extend(zip(x, y, np.zeros_like(g)))
            line.append((np.nan,) * 3)
    chart.ground.setData(*project(angle, np.asarray(line).T))


class Trajectory(QWidget):
    def __init__(self, altitude, playback, model):
        super().__init__()
        self.playback = playback
        self.model = model
        self.track = None
        self.current = None
        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)

        self.angle = QSlider(Qt.Horizontal)
        self.angle.setRange(-180, 180)
        self.angle.setValue(32)

        self.space = pg.PlotWidget(background="#101f30")
        self.space.setAspectLocked(True)
        self.space.hideAxis("left")
        self.space.hideAxis("bottom")
        self.globe = Globe(self.space, self.angle)
        col.addWidget(self.globe)
        self.base = self.space.plot(pen=pg.mkPen(GRAY, width=2))
        self.day = self.space.plot(pen=pg.mkPen(GOLD, width=2))
        dotted = pg.mkPen(PINK, width=2.5, style=Qt.DashLine)
        self.fit3 = self.space.plot(pen=dotted)
        self.fit2 = altitude.plot(pen=dotted, name="History fit")
        self.dot = self.space.plot(
            pen=None, symbol="o", symbolBrush="white", symbolSize=7
        )
        self.angle.valueChanged.connect(self.update_view)
        playback.slider.valueChanged.connect(self.update_view)

    def reset(self):
        self.current = None
        self.track = None
        self.space.enableAutoRange()
        self.update_view()

    def update_view(self, *_):
        pair = self.playback.pair
        for item in (self.base, self.day, self.fit2, self.fit3, self.dot):
            item.clear()
        if not pair:
            self.globe.present(None)
            if hasattr(self.space, "ground"):
                self.space.ground.clear()
                self.space.grid_key = None
            self.model.show_state(0, "PRELAUNCH", 0)
            return
        a = self.angle.value()
        for curve, item in zip(pair, (self.base, self.day)):
            item.setData(*project(a, xyz(curve)))
        ref = pair[-1]
        ground(self.space, a, max(1, ref["peak"] * 0.14))
        t = min(ref["t"][-1], self.playback.slider.value() / 1000)
        self.model.playback(ref, t)
        point = np.array([np.interp(t, ref["t"], ref[k]) for k in ("x", "y", "h")])
        self.dot.setData(*project(a, point[:, None]))
        if ref is not self.current or t < self.last:
            self.current = ref
            # Match only elapsed weather samples against the frozen project run.
            self.track = Track(pair[0])
            self.index = 0
            self.event = 0
            self.phase = ""
        self.last = t
        events = ref.get("events", [])
        while self.index < len(ref["t"]) and ref["t"][self.index] <= t:
            i = self.index
            self.index += 1
            stamp = ref["t"][i]
            while self.event < len(events) and events[self.event][0] <= stamp:
                self.phase = events[self.event][1]
                self.event += 1
            if self.track.rows and self.track.rows[-1]["ts"] >= stamp:
                continue
            self.track.add(
                decode(
                    dict(
                        ts=stamp,
                        alt_m=ref["h"][i],
                        east_m=ref["x"][i],
                        north_m=ref["y"][i],
                        phase=self.phase,
                    )
                )
            )
        pred = (
            self.track.estimate(5, 20)
            if len(pair) > 1 and t < ref["t"][-1] - 0.001
            else None
        )
        self.globe.present(
            ref,
            pair[0] if len(pair) > 1 else None,
            marker=point,
            pink=pred[1] if pred else None,
        )
        if pred:
            self.fit2.setData(pred[0], pred[1][2])
            self.fit3.setData(*project(a, pred[1]))
