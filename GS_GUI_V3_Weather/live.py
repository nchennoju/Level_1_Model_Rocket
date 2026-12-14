"""Live overlay, rehearsal and local session replay."""

import csv
import hashlib
import json
import secrets
import time
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QIODevice, Qt, QTimer
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QPushButton,
    QSlider,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from attitude import Attitude
from dispersion import align, clip_path, cloud, rehearsal
from globe import Globe
from rerun import Rerun
from streaming import Track, decode, read_file
from trajectory import GRAY, ground, xyz
from trajectory import project as project_path

GOLD = "#ffd166"
BLUE = "#49c5ff"
PINK = "#ff77b5"


def text(s, role="caption"):
    w = QLabel(s)
    w.setTextFormat(Qt.PlainText)
    w.setObjectName(role)
    return w


def action(name, fn):
    w = QPushButton(name)
    w.clicked.connect(lambda: fn())
    return w


def line(layout, *parts):
    bar = QHBoxLayout()
    for w in parts:
        if w is None:
            bar.addStretch()
        else:
            bar.addWidget(w)
    layout.addLayout(bar)


def chart():
    p = pg.PlotWidget(background="#101f30")
    p.showGrid(x=True, y=True, alpha=0.17)
    p.setMenuEnabled(False)
    return p


def layers(p):
    return (
        p.plot(pen=pg.mkPen(GOLD, width=2)),
        p.plot(pen=pg.mkPen(BLUE, width=2), connect="finite"),
        p.plot(pen=pg.mkPen(PINK, width=2, style=Qt.DashLine), connect="finite"),
        p.plot(pen=None, symbol="o", symbolSize=8, symbolBrush="white"),
    )


class Live(QWidget):
    def __init__(self):
        super().__init__()
        self.engine = Rerun(self)
        self.request = None
        self.pending = None
        self.pending_xml = None
        self.track = None
        self.source = ""
        self.queue = []
        self.index = 0
        self.clock = 0
        self.invalid = 0
        self.last = None
        self.port = QSerialPort(self)
        self.port.setBaudRate(115200)
        self.port.readyRead.connect(self.receive)
        self.port.errorOccurred.connect(self.port_error)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.setInterval(50)
        box = QVBoxLayout(self)
        self.ports = QComboBox()
        self.scan()
        self.connect_button = action("Connect", self.connect_port)
        self.stop = action("Stop", self.halt)
        self.save = action("Save session", self.export)
        self.save.setEnabled(False)
        self.notice = text(
            "Run Flight simulator first, or open a saved overlay session.", "notice"
        )
        self.notice.setWordWrap(True)
        self.rehearse = action("Simulate live", self.demo)
        self.rehearse.setObjectName("primary")
        line(
            box,
            self.rehearse,
            action("Open CSV / session", self.open_file),
            None,
            self.ports,
            action("Scan", self.scan),
            self.connect_button,
            self.stop,
            self.save,
        )
        self.state = text("STANDBY", "section")
        self.metrics = text("—", "metric")
        self.phase = text("No phase reported", "section")
        line(box, self.state, None, self.metrics, None, self.phase)
        self.title = text("NO REFERENCE")
        self.method = text("—", "section")
        self.window = QSpinBox()
        self.horizon = QSpinBox()
        for w, n, m in ((self.window, 5, 60), (self.horizon, 20, 300)):
            w.setRange(1, m)
            w.setValue(n)
            w.setSuffix(" s")
            w.valueChanged.connect(self.redraw)
        line(
            box,
            self.title,
            None,
            text("OpenRocket"),
            text("Weather"),
            text("Measured"),
            text("Estimate"),
            self.method,
            None,
            text("History"),
            self.window,
            text("Ahead"),
            self.horizon,
        )
        for n, c in enumerate((GRAY, GOLD, BLUE, PINK), 2):
            box.itemAt(box.count() - 1).layout().itemAt(n).widget().setStyleSheet(
                "color:" + c
            )
        self.seed = secrets.randbits(32)
        self.correct = QCheckBox("Live correction")
        self.correct.setChecked(True)
        self.mc = QCheckBox("Monte Carlo")
        self.mc.setChecked(True)
        self.landing = QCheckBox("To ground")
        self.landing.setToolTip(
            "Extend the pink curve to the end of the available forecast."
        )
        self.landing.toggled.connect(self.horizon.setDisabled)

        def parameter(default, unit, maximum, tip):
            w = QDoubleSpinBox()
            w.setRange(0, maximum)
            w.setDecimals(1)
            w.setSingleStep(0.5)
            w.setValue(default)
            w.setSuffix(unit)
            w.setToolTip(tip)
            w.valueChanged.connect(self.redraw)
            return w

        self.wind = parameter(
            0.5,
            " m/s",
            30,
            "Steady horizontal drift uncertainty per axis, one standard deviation",
        )
        self.gust = parameter(
            1.5,
            " m/s",
            30,
            "Horizontal gust variation per axis, one standard deviation",
        )
        self.tolerance = parameter(
            5, " %", 50, "One standard deviation of remaining horizontal displacement"
        )
        self.radius = text("R90  —", "section")
        self.radius.setToolTip(
            "Radius containing 90% of 500 modeled scenarios. This is an illustrative spread, not a guarantee."
        )
        line(
            box,
            self.correct,
            self.landing,
            self.mc,
            None,
            text("Wind σ"),
            self.wind,
            text("Gust σ"),
            self.gust,
            text("Drift σ"),
            self.tolerance,
            None,
            self.radius,
        )
        for field in (self.correct, self.mc, self.landing):
            field.toggled.connect(self.redraw)
        self.window.valueChanged.connect(self.changed_window)
        splitter = QSplitter(Qt.Horizontal)
        box.addWidget(splitter, 1)
        left = QWidget()
        col = QVBoxLayout(left)
        col.setContentsMargins(0, 0, 0, 0)
        self.top = chart()
        self.top.setLabel("left", "Relative altitude", "m")
        self.base_alt = self.top.plot(pen=pg.mkPen(GRAY, width=2))
        self.primary = layers(self.top)
        self.lower = chart()
        self.lower.setXLink(self.top)
        self.lower.setLabel("bottom", "Elapsed", "s")
        self.channels = [
            self.lower.plot(pen=pg.mkPen(c, width=1.6), connect="finite")
            for c in (BLUE, GOLD, "#89eac1")
        ]
        self.view = QComboBox()
        self.view.addItems(
            [
                "Altitude error  /  measured − reference",
                "Vertical speed  /  measured & reference",
                "Attitude  /  roll · pitch · yaw",
            ]
        )
        self.view.currentIndexChanged.connect(self.redraw)
        col.addWidget(self.top, 3)
        line(col, self.view, None, action("Fit", self.fit))
        col.addWidget(self.lower, 2)
        splitter.addWidget(left)
        right = QWidget()
        side = QVBoxLayout(right)
        side.setContentsMargins(8, 0, 0, 0)
        self.angle = QSlider(Qt.Horizontal)
        self.angle.setRange(-180, 180)
        self.angle.setValue(32)
        self.angle.valueChanged.connect(self.redraw)
        self.plan = QCheckBox("Top down")
        self.plan.toggled.connect(self.angle.setDisabled)
        self.plan.toggled.connect(self.redraw)

        self.space = chart()
        self.space.setAspectLocked(True)
        self.space.hideAxis("left")
        self.space.hideAxis("bottom")
        self.base_map = self.space.plot(pen=pg.mkPen(GRAY, width=2))
        self.spatial = layers(self.space)
        self.scatter = self.space.plot(
            pen=None,
            symbol="o",
            symbolSize=3,
            symbolPen=None,
            symbolBrush=(255, 125, 184, 85),
        )
        self.circle = self.space.plot(pen=pg.mkPen("#ff9acd", width=1.7))
        self.globe = Globe(self.space, self.angle, self.plan)
        side.addWidget(self.globe, 3)
        self.fix = text("No position")
        side.addWidget(self.fix)
        side.addWidget(text("EVENTS   /   ELAPSED SECONDS", "section"))
        self.markers = []
        self.log = QListWidget()
        side.addWidget(self.log, 1)
        splitter.addWidget(right)
        self.attitude = Attitude()
        splitter.addWidget(self.attitude)
        splitter.setSizes([560, 355, 305])
        self.play = action("Play", self.toggle)
        self.speed = QComboBox()
        self.speed.addItems(["1×", "2×", "5×", "10×"])
        self.seek = QSlider(Qt.Horizontal)
        self.seek.setRange(0, 10000)
        self.seek.sliderPressed.connect(
            lambda: self.toggle() if self.timer.isActive() else None
        )
        self.seek.actionTriggered.connect(
            lambda _: (
                QTimer.singleShot(0, lambda: self.jump(self.seek.value()))
                if not self.seek.isSliderDown()
                else None
            )
        )
        self.seek.sliderReleased.connect(lambda: self.jump(self.seek.value()))
        self.zero = action("Mark T+0", self.mark)
        self.zero.setEnabled(False)
        self.age = text("—")
        line(box, self.play, self.speed, self.seek, self.zero, self.age)
        box.addWidget(self.notice)
        self.controls()

    def fit(self):
        for p in (self.top, self.lower, self.space):
            p.enableAutoRange()

    def scan(self):
        self.ports.clear()
        self.ports.addItems(
            [p.portName() for p in QSerialPortInfo.availablePorts()] or ["No ports"]
        )

    def reference(self, ref=None, name="", request=None, baseline=None, xml=None):
        self.request = request
        self.pending_xml = xml
        self.pending = dict(ref, label=name) if ref else None
        if xml and self.pending:
            self.pending["model_hash"] = hashlib.sha256(xml).hexdigest()
        if baseline is not None:
            self.pending["baseline"] = baseline
        if self.track is None:
            self.title.setText(name if ref else "NO REFERENCE")
        if ref:
            self.notice.setText(
                "Ready for a new session · "
                + name
                + "   /   Existing sessions keep their original reference."
            )
        elif not self.port.isOpen():
            self.notice.setText(
                "Run Flight simulator for a new reference. Saved sessions include their own."
            )

    def controls(self):
        live = self.port.isOpen()
        self.zero.setEnabled(live)
        self.play.setEnabled(bool(self.queue))
        self.seek.setEnabled(bool(self.queue))
        self.play.setText("Pause" if self.timer.isActive() and self.queue else "Play")
        for w in (self.rehearse, self.connect_button, self.ports):
            w.setEnabled(not live)
        self.stop.setEnabled(live or self.timer.isActive())

    def halt(self):
        self.timer.stop()
        self.engine.stop()
        if self.port.isOpen():
            self.port.close()
        self.state.setText("STOPPED")
        self.controls()
        self.redraw()

    def reset(self, ref, source):
        if ref is self.pending:
            self.session_request = self.request
            self.attitude.project(self.pending_xml)
        elif not self.track or ref is not self.track.ref:
            self.session_request = None
            same = self.pending_xml and hashlib.sha256(
                self.pending_xml
            ).hexdigest() == ref.get("model_hash")
            self.attitude.project(self.pending_xml if same else None)
        self.engine.begin(self.session_request)
        self.frames = []
        self.track = Track(ref)
        self.method.setText("—")
        self.source = source
        self.title.setText(str(ref.get("label", "Reference"))[:47])
        self.index = self.invalid = 0
        self.last = None
        self.clock = 0
        for p, item in self.markers:
            p.removeItem(item)
        self.markers.clear()
        self.log.clear()
        self.save.setEnabled(False)
        self.age.setText("—")
        self.seek.setValue(0)
        self.fit()
        self.redraw()

    def changed_window(self):
        # Do not keep showing a result computed with the previous window.
        self.engine.last = -1
        self.redraw()

    def options(self):
        return dict(
            seed=self.seed,
            wind=self.wind.value(),
            gust=self.gust.value(),
            tolerance=self.tolerance.value(),
        )

    def demo(self):
        if not self.pending:
            self.notice.setText("Run Flight simulator first.")
            return
        if self.port.isOpen():
            return
        self.seed = secrets.randbits(32)
        rows = list(rehearsal(self.pending, **self.options()))
        self.start(self.pending, rows, "SIM LIVE")
        self.notice.setText(
            "Synthetic packets · New gusts each run · 500 drift scenarios · R90 is illustrative. Restart to apply input changes to the simulated flight."
        )

    def start(self, ref, rows, source):
        self.halt()
        self.queue = rows
        self.reset(ref, source)
        if source == "SESSION":
            self.window.setValue(ref["history"])
            self.horizon.setValue(ref["horizon"])
            options = ref.get("dispersion", {})
            self.seed = int(options.get("seed", 34))
            for field, key, default in (
                (self.wind, "wind", 0.5),
                (self.gust, "gust", 1.5),
                (self.tolerance, "tolerance", 5),
            ):
                field.setValue(float(options.get(key, default)))
            self.landing.setChecked(bool(options.get("landing", False)))
            self.correct.setChecked(bool(options.get("correct", True)))
            self.mc.setChecked(bool(options.get("mc", True)))
        self.notice.setText(
            "Playback · first packet is T+0. Pink uses the reference and received samples only."
        )
        self.toggle()

    def open_file(self):
        if self.port.isOpen():
            self.notice.setText("Stop serial capture before opening a file.")
            return
        path, _ = QFileDialog.getOpenFileName(
            self, "Replay telemetry", "", "Telemetry (*.csv *.json)"
        )
        if path:
            try:
                ref, rows = read_file(path)
                if not ref and not self.pending:
                    raise ValueError("Run Flight simulator before opening CSV.")
                self.start(ref or self.pending, rows, "SESSION" if ref else "CSV")
            except (
                ValueError,
                TypeError,
                KeyError,
                IndexError,
                AttributeError,
                OSError,
                OverflowError,
                csv.Error,
            ) as exc:
                self.notice.setText(str(exc))

    def export(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Save session including GPS positions", "", "Session (*.json)"
        )
        if path:
            try:
                reference = {k: v for k, v in self.track.ref.items() if k != "frames"}
                doc = {
                    "format": "overlay-1",
                    "samples": self.track.rows,
                    "reference": reference,
                    "frames": self.frames,
                    "history": self.window.value(),
                    "horizon": self.horizon.value(),
                    "source": self.source,
                    "dispersion": dict(
                        **self.options(),
                        landing=self.landing.isChecked(),
                        correct=self.correct.isChecked(),
                        mc=self.mc.isChecked(),
                    ),
                }
                Path(path).write_text(json.dumps(doc, allow_nan=False), encoding="utf8")
                self.notice.setText(
                    "Saved reference and received telemetry through the current frame, including GPS if available."
                )
            except (OSError, ValueError, TypeError) as exc:
                self.notice.setText(str(exc))

    def toggle(self):
        if self.timer.isActive():
            self.timer.stop()
            self.state.setText(self.source + "   /   PAUSED")
        elif self.queue:
            if self.index == len(self.queue):
                self.reset(self.track.ref, self.source)
            if not self.engine.active and self.session_request:
                self.engine.begin(self.session_request)
            self.previous = time.monotonic()
            self.timer.start()
            self.tick()
        self.controls()

    def jump(self, value):
        if not self.queue:
            return
        target = value / 10000 * (self.queue[-1]["ts"] - self.queue[0]["ts"])
        if target < self.clock:
            self.reset(self.track.ref, self.source)
        if not self.engine.active and self.session_request:
            self.engine.begin(self.session_request)
        self.clock = target
        self.previous = time.monotonic()
        self.tick()

    def mark(self):
        if self.port.isOpen():
            self.reset(self.track.ref, self.source)
            self.buffer = b""
            self.port.readAll()
            self.notice.setText("T+0 starts at next valid packet. Pre-roll cleared.")

    def connect_port(self):
        if not self.pending:
            self.notice.setText("Run Flight simulator before connecting.")
            return
        self.halt()
        self.port.setPortName(self.ports.currentText())
        self.buffer = b""
        if not self.port.open(QIODevice.ReadOnly):
            self.notice.setText(self.port.errorString())
            return
        self.queue = []
        self.reset(self.pending, "SERIAL")
        self.timer.start()
        self.controls()
        self.notice.setText(
            "115200 baud · First valid packet starts T+0. Mark T+0 clears pre-roll. Save before replacing a session."
        )

    def port_error(self, err):
        if err == QSerialPort.ResourceError and self.port.isOpen():
            message = self.port.errorString()
            self.halt()
            self.notice.setText("Disconnected · " + message)

    def receive(self):
        self.feed(bytes(self.port.readAll()))

    def feed(self, data):
        *lines, self.buffer = (self.buffer + data).split(b"\n")
        if len(self.buffer) > 65536:
            self.buffer = b""
            self.invalid += 1
        for line in lines:
            try:
                self.track.add(decode(json.loads(line)))
                self.last = time.monotonic()
            except (ValueError, OverflowError, TypeError, RecursionError):
                self.invalid += 1

    def tick(self):
        now = time.monotonic()
        if self.queue:
            if self.timer.isActive():
                self.clock += (now - self.previous) * [1, 2, 5, 10][
                    self.speed.currentIndex()
                ]
            self.previous = now
            end = self.queue[-1]["ts"] - self.queue[0]["ts"]
            while (
                self.index < len(self.queue)
                and self.queue[self.index]["ts"] - self.queue[0]["ts"]
                <= self.clock + 1e-8
            ):
                self.track.add(self.queue[self.index])
                self.index += 1
            if not self.seek.isSliderDown():
                self.seek.setValue(int(min(1, self.clock / max(end, 0.000001)) * 10000))
            done = self.index == len(self.queue)
            self.state.setText(
                self.source
                + (
                    "   /   END"
                    if done
                    else "   /   PLAY"
                    if self.timer.isActive()
                    else "   /   PAUSED"
                )
            )
            if done:
                self.timer.stop()
                self.controls()
            self.age.setText(f"{self.index:,} / {len(self.queue):,}")
        else:
            age = now - self.last if self.last else None
            self.state.setText(
                "SERIAL   /   "
                + ("WAITING" if age is None else "STALE" if age > 2 else "LIVE")
            )
            self.age.setText(
                (f"{age:.1f} s old" if age is not None else "Waiting")
                + f"   ·   {self.invalid} rejected"
            )
        self.redraw()

    def prediction(self, tr, t):
        window, horizon = self.window.value(), float("inf")
        if not self.correct.isChecked():
            self.method.setText("OFF")
            return None
        if tr.phase.upper() in ("LANDED", "GROUND_HIT", "SIMULATION_END"):
            return None
        self.engine.submit(tr, window)
        if "frames" in tr.ref:
            while len(self.frames) < len(tr.ref["frames"]):
                frame = tr.ref["frames"][len(self.frames)]
                if frame["received"] > t:
                    break
                self.frames.append(frame)
        elif self.engine.frame is not None:
            frame = self.engine.frame
            self.engine.frame = None
            if t >= frame["sample"] and len(frame["t"]) >= 2:
                self.frames.append(dict(frame, received=t))
        if self.frames:
            f = self.frames[-1]
            if (
                tr.points[tr.start][0] <= f["sample"] <= t
                and f.get("window", window) == window
                and t - f["sample"] < 2
                and f["t"][-1] > t
            ):
                u = np.linspace(t, min(t + horizon, f["t"][-1]), 160)
                path = np.array([np.interp(u, f["t"], f[k]) for k in ("x", "y", "h")])
                align(path, tr.points[-1][1:])
                path[2] = np.maximum(0, path[2])
                self.method.setText("OR  /  %.1fs" % (t - f["sample"]))
                self.method.setToolTip("OpenRocket rerun · age in telemetry seconds")
                return u, path
        pred = tr.estimate(window, horizon)
        self.method.setText("FIT" if pred else "—")
        self.method.setToolTip(
            self.engine.reason
            or "Rolling reference fit while waiting for an engine update"
        )
        return pred

    def redraw(self, *_):
        tr = self.track
        if tr is None:
            return
        self.radius.setText("R90  —")
        for curve in (
            *self.primary,
            *self.spatial,
            *self.channels,
            self.scatter,
            self.circle,
        ):
            curve.clear()
        base = tr.ref.get("baseline")
        color = GOLD if base else GRAY
        self.channels[1].setPen(
            pg.mkPen(color if self.view.currentIndex() == 1 else GOLD, width=1.6)
        )
        self.primary[0].setPen(pg.mkPen(color, width=2))
        self.spatial[0].setPen(pg.mkPen(color, width=2))
        self.base_alt.clear()
        self.base_map.clear()
        self.primary[0].setData(tr.t, tr.xyz[2])

        def screen(coords):
            return (
                coords[:2]
                if self.plan.isChecked()
                else project_path(self.angle.value(), coords)
            )

        def project(i, coords):
            self.spatial[i].setData(*screen(coords))

        if base:
            self.base_alt.setData(base["t"], base["h"])
            self.base_map.setData(*screen(xyz(base)))
        ground(self.space, self.angle.value(), max(1, max(tr.ref["h"]) * 0.14))
        self.space.ground.setVisible(not self.plan.isChecked())
        project(0, tr.xyz)
        if not tr.rows:
            self.globe.present(tr.ref, base)
            self.attitude.telemetry(tr, True)
            self.metrics.setText("—")
            self.phase.setText("Awaiting telemetry")
            self.fix.setText("No position")
            return
        self.save.setEnabled(True)
        while self.log.count() < len(tr.events):
            t, event = tr.events[self.log.count()]
            if len(self.markers) < 160:
                for plot in (self.top, self.lower):
                    marker = pg.InfiniteLine(
                        t, angle=90, pen=pg.mkPen("#597385", style=Qt.DotLine)
                    )
                    marker.setToolTip(event)
                    plot.addItem(marker, ignoreBounds=True)
                    self.markers.append((plot, marker))
            self.log.addItem(f"{t:7.2f}    {event}")
            self.log.scrollToBottom()
        stride = max(1, len(tr.points) // 4000)
        selected = list(range(0, len(tr.points) - 1, stride)) + [len(tr.points) - 1]
        t, x, y, h = np.array([tr.points[i] for i in selected]).T
        stale = (
            self.source == "SERIAL"
            and (
                not self.port.isOpen()
                or not self.last
                or time.monotonic() - self.last > 2
            )
        ) or (self.queue and self.clock - t[-1] > 2)
        self.attitude.telemetry(tr, stale)
        self.metrics.setText(f"T+{t[-1]:.2f} s    /    {h[-1]:.1f} m")
        self.phase.setText(
            {
                "RECOVERY_DEVICE_DEPLOYMENT": "RECOVERY DEPLOYED",
                "BURNOUT": "COAST",
                "LIFTOFF": "ASCENT",
            }.get(tr.phase, tr.phase.replace("_", " ")[:28])
        )
        self.fix.setText(
            f"E {x[-1]:+.1f} m   /   N {y[-1]:+.1f} m"
            if np.isfinite(x[-1] + y[-1])
            else "Position unavailable   /   altitude only"
        )
        gaps = np.where(np.diff(t) > 2)[0] + 1 if stride == 1 else []

        def broken(a):
            return np.insert(a, gaps, np.nan) if len(gaps) else a

        marker = pink = footprint = dots = None
        self.primary[1].setData(broken(t), broken(h))
        project(1, (broken(x), broken(y), broken(h)))
        self.method.setText("—")
        if stale:
            self.fix.setText("Last received position   /   stale")
        if not stale:
            marker = (x[-1], y[-1], h[-1])
            self.primary[3].setData(t[-1:], h[-1:])
            project(3, (x[-1:], y[-1:], h[-1:]))
            pred = self.prediction(tr, t[-1])
            if pred is not None:
                if not self.landing.isChecked():
                    pred = clip_path(pred, self.horizon.value())
                if self.mc.isChecked():
                    spread = cloud(pred, **self.options())
                    if spread:
                        points, center, radius = spread
                        height = pred[1][2, -1]
                        angle = np.linspace(0, 2 * np.pi, 120)
                        ring = center[:, None] + radius * np.array(
                            [np.cos(angle), np.sin(angle)]
                        )
                        footprint = np.vstack((ring, np.full(ring.shape[1], height)))
                        dots = np.vstack((points.T, np.full(len(points), height)))
                        for item, xy in ((self.scatter, points.T), (self.circle, ring)):
                            item.setData(
                                *screen(np.vstack((xy, np.full(xy.shape[1], height))))
                            )
                        where = (
                            "Ground"
                            if height <= 0.01
                            else f"+{pred[0][-1] - t[-1]:.1f}s"
                        )
                        self.radius.setText(f"{where}  R90  {radius:.1f} m")
                self.primary[2].setData(pred[0], pred[1][2])
                project(2, pred[1])
                pink = pred[1]
        self.globe.present(
            tr.ref,
            base,
            origin=tr.origin,
            marker=marker,
            blue=np.array([broken(x), broken(y), broken(h)]),
            pink=pink,
            ring=footprint,
            cloud=dots,
        )
        mode = self.view.currentIndex()
        self.lower.setLabel(
            "left",
            ["Difference", "Vertical speed", "Attitude"][mode],
            ["m", "m/s", "°"][mode],
        )
        if mode == 0:
            self.channels[0].setData(
                broken(t), broken(h - np.interp(t, tr.t, tr.xyz[2], right=np.nan))
            )
        elif mode == 1:
            for i, (times, values) in enumerate(((t, h), (tr.t, tr.xyz[2]))):
                dt = np.diff(times)
                v = np.divide(
                    np.diff(values),
                    dt,
                    out=np.full_like(dt, np.nan),
                    where=(dt > 0) & (dt <= 2),
                )
                self.channels[i].setData(times[1:], v)
        else:
            for curve, key in zip(self.channels, ("roll", "pitch", "yaw")):
                values = np.array([tr.rows[i][key] for i in selected], float)
                curve.setData(broken(t), broken(values))
