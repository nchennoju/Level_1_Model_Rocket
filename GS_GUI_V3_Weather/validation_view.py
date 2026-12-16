"""Read-only comparison of a recording with the reference saved alongside it."""

import numpy as np
import pyqtgraph as pg
from PySide6.QtWidgets import (
    QComboBox, QFileDialog, QHBoxLayout, QListWidget, QVBoxLayout, QWidget,
)
from flight_library import label, line, button
from live import chart
import missions
from streaming import read_session
from validation import Comparison

BLUE, GOLD, MINT, PINK = "#49c5ff", "#ffd166", "#42f5d1", "#ff77b5"


class Validation(QWidget):
    def __init__(self, console, table, put):
        super().__init__()
        self.console = console
        self.put = put
        self.session = None
        self.result = None
        box = QVBoxLayout(self)
        self.files = QComboBox()
        self.files.setMinimumWidth(215)
        self.files.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.files.setMinimumContentsLength(24)
        self.mode = QComboBox()
        self.mode.currentIndexChanged.connect(self.draw)
        self.export = button("Export CSV", self.save)
        self.export.setEnabled(False)
        line(box, self.files, button("Analyze archive", self.archive, True),
             button("Use active samples", self.active), None,
             label("COMPARE WITH", "section"), self.mode, self.export)
        self.info = label("Choose an archived flight or open telemetry in Live overlay and use active samples.", "notice")
        box.addWidget(self.info)
        self.metrics = []
        cards = QHBoxLayout()
        box.addLayout(cards)
        for name in ("ALTITUDE RMSE", "HORIZONTAL RMSE", "ALTITUDE BIAS", "ENGINE +5 S RMSE", "DELIVERY"):
            panel = QWidget()
            panel.setObjectName("panel")
            v = QVBoxLayout(panel)
            v.addWidget(label(name, "section"))
            value = label("—", "metric")
            v.addWidget(value)
            self.metrics.append(value)
            cards.addWidget(panel)
        body = QHBoxLayout()
        box.addLayout(body, 1)
        left = QVBoxLayout()
        body.addLayout(left, 3)
        self.top = chart()
        self.top.setLabel("left", "Altitude", "m")
        self.top.addLegend(offset=(10, 8))
        left.addWidget(self.top, 3)
        self.detail = QComboBox()
        self.detail.addItems(["Received − comparison altitude", "Horizontal separation",
                              "Received − archived engine altitude (+5 s)"])
        self.detail.currentIndexChanged.connect(self.residual)
        line(left, self.detail, None, button("Fit", self.fit))
        self.lower = chart()
        self.lower.setXLink(self.top)
        self.lower.setLabel("left", "Error", "m")
        self.lower.setLabel("bottom", "Elapsed", "s")
        left.addWidget(self.lower, 2)
        side = QVBoxLayout()
        body.addLayout(side, 2)
        side.addWidget(label("SHARED TIMESTAMPS   /   RECEIVED − COMPARISON", "section"))
        self.table = table(["Metric", "Received", "Compare", "Delta"])
        self.table.horizontalHeader().setSectionResizeMode(0, self.table.horizontalHeader().ResizeMode.ResizeToContents)
        side.addWidget(self.table, 2)
        side.addWidget(label("RECORDED EVENTS   /   SELECT TO ZOOM", "section"))
        self.events = QListWidget()
        self.events.currentRowChanged.connect(self.focus)
        side.addWidget(self.events, 3)
        self.note = label("", "notice")
        side.addWidget(self.note)
        self.status = label("", "notice")
        box.addWidget(self.status)

    def refresh(self):
        previous = self.files.currentData()
        entries, _ = missions.catalog(self.console.library.folder)
        self.files.clear()
        for path, entry in entries:
            if entry["count"]:
                self.files.addItem(entry["name"] + " · " + entry["saved"][:16], str(path))
        self.files.setCurrentIndex(max(0, self.files.findData(previous)))
        self.files.setPlaceholderText("No archived flights" if not self.files.count() else "Choose a flight")

    def archive(self):
        from pathlib import Path
        if not self.files.currentData():
            self.status.setText("Archive a flight in Flight library first, or use active samples.")
            return
        self.load(Path(self.files.currentData()))

    def load(self, path):
        try:
            meta, _, _, session = missions.unpack(path)
            if not session:
                raise ValueError("Select a flight with recorded samples.")
            self.compare(meta["name"], session)
        except Exception as exc:
            self.status.setText("Cannot read recording · " + str(exc))

    def active(self):
        overlay = self.console.overlay
        if not overlay.track or not overlay.track.rows:
            self.status.setText("No samples yet. Open a CSV or session in Live overlay, or start a rehearsal.")
            return
        try:
            self.compare("Active snapshot", read_session(overlay.session_document()))
        except (ValueError, TypeError, KeyError) as exc:
            self.status.setText("Cannot compare active recording · " + str(exc))

    def compare(self, name, session):
        self.session = session
        self.name = name
        ref, _ = session
        self.mode.blockSignals(True)
        self.mode.clear()
        self.mode.addItem("Reference")
        if "baseline" in ref:
            self.mode.addItem("Project")
        if "_truth" in ref:
            self.mode.addItem("Synthetic truth")
        self.mode.blockSignals(False)
        self.draw()

    def draw(self):
        if self.session is None:
            return
        ref, rows = self.session
        mode = self.mode.currentText()
        r = self.result = Comparison(ref, rows, mode)
        source = "Synthetic" if "_truth" in ref else ref.get("original_source", "Session")
        self.info.setText(f"{self.name}   /   {source}   ·   {len(rows):,} samples   ·   "
                          f"{r.valid.sum():,} matched   ·   {np.isfinite(r.xy).sum():,} XY pairs   ·   "
                          f"{len(r.forecast_t)} engine checks   ·   First packet = T+0")
        for value, (_, metric, unit) in zip(self.metrics, r.stats):
            value.setText("—" if metric is None else f"{metric:.2f} {unit}")
        self.top.clear()
        self.top.plot(r.clock, r.expected, pen=pg.mkPen(MINT if mode=="Synthetic truth" else GOLD, width=2), name=mode)
        self.top.plot(np.insert(r.time, r.gaps, np.nan), np.insert(r.alt, r.gaps, np.nan),
                      symbol="o" if len(r.time) < 200 else None, symbolSize=4, symbolBrush=BLUE,
                      connect="finite", pen=pg.mkPen(BLUE, width=2), name="Received")
        self.table.setRowCount(len(r.summary))
        for i, (key, a, b) in enumerate(r.summary):
            self.put(self.table, i, [key, f"{a:.2f}", f"{b:.2f}", f"{a-b:+.2f}"])
        self.events.clear()
        for t, event in r.events:
            self.events.addItem(f"{t:8.2f} s    {event}")
        self.note.setText("Peaks use shared samples only. Sink uses intervals after reported deployment. "
                          "XY assumes a shared origin. Delivery requires synthetic truth. "
                          "Engine checks use stored frames before display adjustments.")
        self.export.setEnabled(True)
        self.detail.setCurrentIndex(0)
        self.residual()
        self.fit()

    def residual(self):
        r = self.result
        if r is None:
            return
        i = self.detail.currentIndex()
        self.lower.clear()
        self.lower.addItem(pg.InfiniteLine(pos=0, angle=0, pen="#44657b"))
        if i == 2:
            values = r.forecast_error
            self.lower.plot(r.forecast_t, values, pen=None, symbol="o", symbolSize=5, symbolBrush=PINK)
        else:
            values = r.xy if i else r.error
            self.lower.plot(np.insert(r.time, r.gaps, np.nan), np.insert(values, r.gaps, np.nan),
                            connect="finite", pen=pg.mkPen(BLUE, width=1.6))
        self.status.setText("No matching samples for this metric." if not np.isfinite(values).any()
                            else "Review time alignment and altitude datum before interpreting differences.")

    def fit(self):
        self.top.enableAutoRange()
        self.lower.enableAutoRange(axis="y")

    def focus(self, i):
        if i >= 0:
            t = self.result.events[i][0]
            self.top.setXRange(max(0, t - 3), t + 3, padding=0)

    def save(self):
        path, _ = QFileDialog.getSaveFileName(self, "Export matched samples", "comparison.csv", "CSV (*.csv)")
        if path:
            try:
                self.result.save(path)
                self.status.setText("Saved received samples and matched errors.")
            except OSError as exc:
                self.status.setText(str(exc))
