"""Mission Control V3 Weather."""

import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import pyqtgraph as pg
from PySide6.QtCore import QProcess, Qt, QTimer, QUrl
from PySide6.QtNetwork import QNetworkAccessManager, QNetworkRequest
from PySide6.QtPositioning import QGeoPositionInfoSource
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

import weather
from attitude import Attitude
from live import Live
from flight_library import Library
from playback import Playback
from project import read_design
from trajectory import GOLD, GRAY, Trajectory

HERE = Path(__file__).resolve().parent
STYLE = """
QWidget{color:#e7effa;font:10pt "Segoe UI";background:#09131f}
QFrame#panel,QFrame#panel QLabel{background:#101f30}
QFrame#panel{border:1px solid #223850;border-radius:12px}
QLabel#title{font:700 17pt "Segoe UI"}
QLabel#caption{font:600 9pt "Segoe UI";color:#91a9c1}
QLabel#section{font:700 10pt "Segoe UI";color:#57e7cc}
QLabel#metric{font:600 15pt Consolas;color:#f1f7ff}
QLabel#notice{color:#ffcc77;font:10pt "Segoe UI"}
QPushButton,QLineEdit,QComboBox,QPlainTextEdit{background:#192f45;border:1px solid #304964;border-radius:6px;padding:7px 11px}
QPushButton:hover{background:#254461;border-color:#55dbcc}
QPushButton#primary{background:#64e6cd;color:#092325;font-weight:700}
QPushButton:disabled,QComboBox:disabled{color:#75899f;background:#162537}
QTabWidget::pane{border:0}
QTabBar::tab{color:#96aec8;padding:10px 20px;border-bottom:2px solid #193047}
QTabBar::tab:selected{color:#65e4ce;border-bottom:2px solid #65e4ce}
QTableWidget{border:none;background:#101f30;alternate-background-color:#14263a;outline:none}
QTableWidget::item{padding:4px}
QTableWidget::item:selected{background:#234665;color:white}
QHeaderView::section{background:#192f45;border:0;color:#a8bed6;padding:8px;font:600 9pt "Segoe UI"}
QProgressBar{border:none;background:#20354c;border-radius:4px;max-height:9px}
QProgressBar::chunk{background:#54b9ff;border-radius:4px}
QScrollBar:vertical{background:#101f30;width:10px}
QScrollBar::handle:vertical{background:#42647e;border-radius:4px;min-height:15px}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0}
QSplitter::handle{background:#243d54}
QScrollArea{border:none}
"""


def label(text, role="caption", wrap=False):
    w = QLabel(text)
    w.setTextFormat(Qt.TextFormat.PlainText)
    w.setObjectName(role)
    w.setWordWrap(wrap)
    return w


def row(layout, *items):
    h = QHBoxLayout()
    h.setSpacing(10)
    for item in items:
        if item is None:
            h.addStretch()
        else:
            h.addWidget(item)
    layout.addLayout(h)


def button(text, slot, primary=False):
    w = QPushButton(text)
    w.clicked.connect(slot)
    if primary:
        w.setObjectName("primary")
    return w


def panel():
    w = QFrame()
    w.setObjectName("panel")
    layout = QVBoxLayout(w)
    layout.setContentsMargins(16, 16, 16, 16)
    layout.setSpacing(12)
    return w, layout


def table(columns):
    w = QTableWidget(0, len(columns))
    w.setHorizontalHeaderLabels(columns)
    w.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    w.verticalHeader().hide()
    w.verticalHeader().setDefaultSectionSize(38)
    w.setShowGrid(False)
    w.setAlternatingRowColors(True)
    w.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    w.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
    w.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    return w


def put(w, r, values):
    for c, value in enumerate(values):
        item = QTableWidgetItem(str(value))
        item.setToolTip(str(value))
        item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        w.setItem(r, c, item)


def fmt(x, unit="", n=1):
    return "—" if x is None else f"{x:,.{n}f}{unit}"


def cards(layout, titles):
    boxes, values = [], []
    for title in titles:
        w, box = panel()
        box.addWidget(label(title))
        value = label("—", "metric")
        box.addWidget(value)
        boxes.append(w)
        values.append(value)
    row(layout, *boxes)
    return values


class Console(QWidget):
    def __init__(self, project=None):
        super().__init__()
        self.setWindowTitle("Mission Control V3  /  Launch-day weather")
        self.resize(1290, 840)
        self.setMinimumSize(1100, 700)
        self.setStyleSheet(STYLE)
        self.design = None
        self.setAcceptDrops(True)
        self.runs = []
        self.snapshot = None
        self.source = self.reply = None
        self.network = QNetworkAccessManager(self)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 16, 22, 14)
        layout.setSpacing(12)
        self.file = label("No project selected")
        row(
            layout,
            label("MISSION CONTROL", "title"),
            label("V3   /   WEATHER", "section"),
            None,
            self.file,
            button("Open .ork model", self.choose, True),
            button("Save mission", self.go_library),
        )
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)
        self.build_project()
        self.build_weather()
        self.overlay = Live()
        self.build_day()
        self.tabs.addTab(self.overlay, "Live overlay")
        self.status = label("Ready", "notice", True)
        layout.addWidget(self.status)
        self.library = Library(self)
        self.tabs.addTab(self.library, "Flight library")
        from validation_view import Validation
        self.validation = Validation(self, table, put)
        self.tabs.addTab(self.validation, "Validation")
        self.tabs.currentChanged.connect(self.library_changed)
        if project and Path(project).suffix.lower() == ".mission":
            self.library.open_path(Path(project))
            return
        default = HERE.parent / "Bounty.ork"
        if project or default.is_file():
            self.load(project or default)
        else:
            self.status.setText("Open an OpenRocket project or choose Site weather.")

    def go_library(self):
        self.tabs.setCurrentWidget(self.library)
        self.library.name.setFocus()
        self.library.name.selectAll()

    def library_changed(self, *_):
        if self.tabs.currentWidget() is self.validation:
            if self.overlay.queue and self.overlay.timer.isActive():
                self.overlay.toggle()
            self.validation.refresh()
            self.status.setText("Validation uses frozen recordings. Live serial capture continues.")
        if self.tabs.currentWidget() is self.library:
            if self.overlay.queue and self.overlay.timer.isActive():
                self.overlay.toggle()
            self.library.refresh()
            self.status.setText(
                "Open a saved entry on the left, or save the active workspace on the right."
            )

    def build_project(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSpacing(14)
        self.tabs.addTab(page, "Saved simulations")
        self.summary = label("OPENROCKET   /   READ ONLY", "section")
        row(
            layout,
            self.summary,
            None,
            button("Simulate model →", lambda: self.tabs.setCurrentIndex(2), True),
            button("Site weather  →", lambda: self.tabs.setCurrentIndex(1)),
        )
        self.stats = cards(
            layout, ["SAVED PEAK", "TIME TO PEAK", "FLIGHT TIME", "SAVED SAMPLES"]
        )
        split = QSplitter(Qt.Orientation.Vertical)
        layout.addWidget(split, 1)
        self.inventory = table(
            [
                "Simulation",
                "Motor",
                "Status",
                "Peak (m)",
                "Peak (s)",
                "Flight (s)",
                "Samples",
            ]
        )
        self.inventory.setMinimumHeight(124)
        self.inventory.currentCellChanged.connect(self.selected)
        split.addWidget(self.inventory)
        frame, box = panel()
        split.addWidget(frame)
        row(
            box,
            label("SAVED PEAK ALTITUDE", "section"),
            None,
            label("Relative to highest saved result"),
        )
        self.bars = QScrollArea()
        self.bars.setWidgetResizable(True)
        self.bars.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        box.addWidget(self.bars, 1)
        self.note = label("Select a saved simulation.", "notice", True)
        box.addWidget(self.note)
        split.setSizes([220, 240])

    def dragEnterEvent(self, event):
        urls = event.mimeData().urls()
        if (
            len(urls) == 1
            and urls[0].isLocalFile()
            and urls[0].toLocalFile().lower().endswith((".ork", ".mission"))
        ):
            event.acceptProposedAction()

    def dropEvent(self, event):
        if event.mimeData().hasUrls():
            path = Path(event.mimeData().urls()[0].toLocalFile())
            if path.suffix.lower() == ".mission":
                self.library.open_path(path)
            else:
                self.load(path, simulate=True)
            event.acceptProposedAction()

    def choose(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Open project", str(HERE.parent), "OpenRocket (*.ork)"
        )
        if path:
            self.load(path, simulate=True)

    def load(self, path, simulate=False):
        try:
            design = read_design(path)
            creator, runs = design.creator, design.runs
        except Exception as exc:
            self.status.setText(f"Could not open project. {exc}")
            return
        self.design = design
        if path and Path(path).suffix.lower() != ".mission":
            self.library.name.clear()
            self.library.notes.clear()
        self.attitude.project(design.xml)
        self.path = str(Path(path).resolve())
        self.reload_button.setEnabled(True)
        self.model.setText(design.name[:32])
        self.model.setToolTip(self.path)
        self.motor.blockSignals(True)
        self.motor.clear()
        for i, (key, description) in enumerate(design.configs.items(), 1):
            self.motor.addItem(f"{i:02d}   /   {description}", key)
        if design.configs and not runs:
            self.motor.setCurrentIndex(0)
        self.motor.setEnabled(bool(design.configs))
        self.motor.blockSignals(False)
        self.settings.blockSignals(True)
        self.settings.clear()
        for i, run in enumerate(runs):
            self.settings.addItem(f"{i + 1:02d}   /   {run.name}", i)
        self.settings.addItem("OpenRocket defaults", None)
        self.settings.blockSignals(False)
        self.compare.setChecked(bool(self.snapshot))

        self.runs = runs
        self.tabs.setCurrentIndex(0)
        self.file.setText(Path(path).name)
        self.summary.setText(
            f"{creator}    /    {len(runs)} SIMULATIONS    /    READ ONLY"
        )
        w = self.inventory
        w.blockSignals(True)
        w.setRowCount(0)
        w.setRowCount(len(runs))
        peak = max([1] + [r.altitude for r in runs if r.altitude is not None])
        chart = QWidget()
        chart.setStyleSheet("background:#101f30")
        box = QVBoxLayout(chart)
        for i, r in enumerate(runs):
            put(
                w,
                i,
                [
                    r.name,
                    r.motors,
                    {"uptodate": "Up to date", "outdated": "Outdated"}.get(
                        r.status, r.status
                    ),
                    fmt(r.altitude, "", 2),
                    fmt(r.apogee_time, "", 2),
                    fmt(r.duration, "", 2),
                    r.points,
                ],
            )
            bar = QProgressBar()
            bar.setTextVisible(False)
            bar.setRange(0, 1000)
            bar.setValue(max(0, round((r.altitude or 0) * 1000 / peak)))
            name = label(f"{r.name}   /   {r.motors}")
            name.setFixedWidth(210)
            name.setToolTip(name.text())
            name.setText(
                name.fontMetrics().elidedText(
                    name.text(), Qt.TextElideMode.ElideRight, 208
                )
            )
            bar.setMinimumWidth(50)
            value = label(fmt(r.altitude, " m", 2))
            value.setFixedWidth(100)
            row(box, name, bar, value)
            box.addSpacing(9)
        box.addStretch()
        self.bars.setWidget(chart)
        w.blockSignals(False)
        if runs:
            w.setCurrentCell(0, 0)
        self.selected()
        self.status.setText(
            f"{len(design.configs)} motor configurations in project   ·   Select a configuration in Flight simulator. Original design stays unchanged."
            if design.configs
            else "No assigned motor configurations found in this project."
        )
        if simulate:
            self.tabs.setCurrentIndex(2)

    def selected(self, *_):
        i = self.inventory.currentRow()
        r = self.runs[i] if 0 <= i < len(self.runs) else None
        if r:
            self.settings.blockSignals(True)
            self.settings.setCurrentIndex(i)
            self.settings.blockSignals(False)
            pos = self.motor.findData(r.config) if r.config else -1
            self.motor.blockSignals(True)
            self.motor.setCurrentIndex(pos)
            self.motor.blockSignals(False)
        self.invalidate()
        self.from_project.setToolTip(
            "Use the selected simulation’s saved coordinates. Check them before fetching."
        )
        values = (
            [
                fmt(r.altitude, " m", 2),
                fmt(r.apogee_time, " s", 2),
                fmt(r.duration, " s", 2),
                str(r.points),
            ]
            if r
            else ["—"] * 4
        )
        for field, value in zip(self.stats, values):
            field.setText(value)
        if not r:
            self.note.setText(
                "No saved simulations. Use Flight simulator with OpenRocket defaults and a project motor configuration."
            )
        elif not r.points:
            self.note.setText(
                f"{r.name}   /   No saved trajectory samples. A summary cannot be replayed as a 3D path."
            )
        else:
            self.note.setText(
                f"{r.name}   /   {r.points} saved data points across all branches. Inventory only."
            )

    def build_weather(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSpacing(12)
        self.tabs.addTab(page, "Site weather")
        self.lat, self.lon = QLineEdit(), QLineEdit()
        for edit, title in [(self.lat, "Latitude"), (self.lon, "Longitude")]:
            edit.setPlaceholderText(title)
            edit.setAccessibleName(title)
            edit.setMaximumWidth(135)
            edit.textChanged.connect(self.site_changed)
        self.from_project = button("Project site", self.project_site)
        self.from_project.setEnabled(False)
        self.locate = button("Use device", self.device)
        self.fetch = button("Fetch weather", self.download, True)
        self.refresh = QTimer(self)
        self.refresh.setInterval(900000)
        self.refresh.timeout.connect(self.download)
        self.live = QCheckBox("Refresh every 15 min")
        self.live.setEnabled(False)
        self.live.toggled.connect(
            lambda active: self.refresh.start() if active else self.refresh.stop()
        )
        row(
            layout,
            label("SITE", "section"),
            self.lat,
            self.lon,
            self.from_project,
            self.locate,
            None,
            self.live,
            self.fetch,
        )
        layout.addWidget(
            label(
                "Decimal degrees  ·  Fetch sends only the chosen coordinates to Open-Meteo. Check project defaults before use.",
                wrap=True,
            )
        )
        self.hours = QComboBox()
        self.hours.setMinimumWidth(255)
        self.hours.currentIndexChanged.connect(self.show_hour)
        self.save = button("Save snapshot", self.export)
        self.save.setEnabled(False)
        row(
            layout,
            label("VALID TIME   /   UTC", "section"),
            self.hours,
            None,
            button("Flight simulator →", lambda: self.tabs.setCurrentIndex(2), True),
            button("Open snapshot", self.restore),
            self.save,
        )
        self.surface = cards(
            layout,
            [
                "TEMP  /  2 M",
                "HUMIDITY  /  2 M",
                "SURFACE PRESS.",
                "WIND  /  10 M",
                "FROM",
                "DEW POINT",
            ],
        )
        self.origin = label(
            "No forecast loaded. Use a saved snapshot for offline viewing.",
            "notice",
            True,
        )
        layout.addWidget(self.origin)
        self.upper = label("Hourly wind profile")
        row(
            layout, label("UPPER AIR   /   MODEL FORECAST", "section"), None, self.upper
        )
        self.profile = table(
            [
                "Layer",
                "m AGL",
                "m MSL",
                "Air (°C)",
                "RH (%)",
                "Speed (m/s)",
                "From (°)",
                "Relative speed",
            ]
        )
        self.profile.verticalHeader().setDefaultSectionSize(30)
        layout.addWidget(self.profile, 1)
        credit = QLabel(
            '<a style="color:#73ccff" href="https://open-meteo.com/">Weather data by Open-Meteo</a>   ·   Model estimates · AGL relative to grid elevation · Pressure levels use geopotential height · — unavailable'
        )
        credit.setOpenExternalLinks(True)
        layout.addWidget(credit)

    def coordinates(self):
        lat, lon = float(self.lat.text()), float(self.lon.text())
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError("Invalid coordinates")
        return lat, lon

    def site_changed(self):
        self.live.setChecked(False)
        self.live.setEnabled(False)
        self.upper.setText("Hourly wind profile")
        self.cancel_request()
        self.snapshot = None
        self.conditions = None
        self.invalidate()
        self.save.setEnabled(False)
        self.hours.clear()
        for field in self.surface:
            field.setText("—")
        self.profile.setRowCount(0)
        self.origin.setText("Site changed. Fetch a new forecast or open a snapshot.")

    def set_site(self, site):
        self.lat.setText(str(site[0]))
        self.lon.setText(str(site[1]))

    def project_site(self):
        index = self.settings.currentData()
        if index is None:
            return
        r = self.runs[index]
        if r.site:
            self.set_site(r.site)
            self.status.setText(
                f"{r.name} coordinates loaded. They may be OpenRocket defaults, not your current location."
            )

    def device(self):
        if self.source is None:
            self.source = QGeoPositionInfoSource.createDefaultSource(self)
            if not self.source:
                self.status.setText(
                    "No system location provider. Enter coordinates manually."
                )
                return
            self.source.positionUpdated.connect(self.position)
            self.source.errorOccurred.connect(self.position_error)
        self.locate.setEnabled(False)
        self.location_before = self.lat.text(), self.lon.text()
        self.status.setText(
            "Waiting for device location. No forecast will be fetched automatically."
        )
        self.source.requestUpdate(12000)

    def position(self, info):
        self.locate.setEnabled(True)
        if self.location_before != (self.lat.text(), self.lon.text()):
            self.status.setText("Kept the edited site instead of the pending location.")
            return
        c = info.coordinate()
        if not c.isValid():
            self.position_error()
            return
        self.set_site((round(c.latitude(), 5), round(c.longitude(), 5)))
        self.status.setText(
            "Device coordinates loaded. Check the site before fetching weather."
        )

    def position_error(self, *_):
        self.locate.setEnabled(True)
        self.status.setText(
            "Location unavailable. Check system location permissions or enter the coordinates manually."
        )

    def cancel_request(self):
        if self.reply is not None:
            old, self.reply = self.reply, None
            old.abort()
        self.fetch.setEnabled(True)

    def download(self):
        try:
            site = self.coordinates()
        except ValueError:
            self.status.setText(
                "Enter latitude from −90 to 90 and longitude from −180 to 180."
            )
            return
        self.cancel_request()
        self.fetch.setEnabled(False)
        self.status.setText("Requesting hourly weather from Open-Meteo…")
        req = QNetworkRequest(QUrl(weather.url(*site)))
        req.setTransferTimeout(15000)
        reply = self.network.get(req)
        self.reply = reply
        reply.finished.connect(lambda: self.finished(reply, site))

    def finished(self, reply, site):
        reply.deleteLater()
        if self.reply is not reply:
            return
        self.reply = None
        self.fetch.setEnabled(True)
        if reply.error() != reply.NetworkError.NoError:
            suffix = " Previous forecast retained." if self.snapshot else ""
            self.status.setText(
                f"Weather request failed. {reply.errorString()}{suffix}"
            )
            return
        try:
            self.display(weather.parse(bytes(reply.readAll()), site), "Open-Meteo")
        except Exception as exc:
            self.status.setText(f"Forecast unavailable. {exc}")

    def display(self, snapshot, source):
        previous = (
            self.hours.currentText()
            if source == "Open-Meteo"
            and self.snapshot
            and self.snapshot["site"] == snapshot["site"]
            else ""
        )
        self.cancel_request()
        self.set_site(snapshot["site"])
        self.snapshot = snapshot
        self.hours.blockSignals(True)
        self.hours.clear()
        current = snapshot["data"].get("current")
        if current:
            self.hours.addItem("Current  ·  " + current["time"].replace("T", "  "), -1)
        for idx, stamp in enumerate(snapshot["data"]["hourly"]["time"]):
            self.hours.addItem(stamp.replace("T", "  "), idx)
        pos = self.hours.findText(previous)
        if pos >= 0:
            self.hours.setCurrentIndex(pos)
        if source != "Open-Meteo":
            self.live.setChecked(False)
        self.live.setEnabled(source == "Open-Meteo")
        self.hours.blockSignals(False)
        self.save.setEnabled(True)
        if not previous:
            self.compare.setChecked(True)
        self.provider = source
        self.show_hour(self.hours.currentIndex())
        lat, lon = snapshot["site"]
        self.origin.setText(
            f"{source}   /   {lat:.5f}, {lon:.5f}   /   Retrieved {snapshot['retrieved']}"
        )
        self.status.setText(
            "Weather loaded. Compare weather in Flight simulator uses the selected time. Snapshots include site coordinates."
        )

    def show_hour(self, i):
        if not self.snapshot or i < 0:
            return
        self.conditions = weather.selection(self.snapshot, self.hours.itemData(i))
        for field, key, unit in zip(
            self.surface, weather.LIVE, [" °C", " %", " hPa", " m/s", "°", " °C"]
        ):
            field.setText(fmt(self.conditions[key], unit))
        idx = max(0, self.hours.itemData(i))
        self.upper.setText(
            self.snapshot["data"]["hourly"]["time"][idx].replace("T", "  ")
            + " UTC   ·   Direction from (° true)"
        )
        rows, winds = weather.layers(self.snapshot, self.hours.itemData(i))
        self.upper.setText(self.upper.text() + f"   ·   {len(winds)} usable wind levels")
        self.invalidate()
        self.profile.setRowCount(0)
        self.profile.setRowCount(len(rows))
        peak = max([1] + [r[5] for r in rows if r[5] is not None])
        for j, (level, agl, height, temp, rh, speed, direction) in enumerate(rows):
            put(
                self.profile,
                j,
                [
                    level,
                    fmt(agl, "", 1),
                    fmt(height, "", 1),
                    fmt(temp),
                    fmt(rh, "", 0),
                    fmt(speed),
                    fmt(direction, "", 0),
                    "—" if speed is None else "",
                ],
            )
            if speed is not None:
                bar = QProgressBar()
                bar.setRange(0, 1000)
                bar.setTextVisible(False)
                bar.setValue(round(speed * 1000 / peak))
                cell = QWidget()
                cell.setStyleSheet("background:transparent")
                layout = QVBoxLayout(cell)
                layout.setContentsMargins(8, 0, 8, 0)
                layout.addWidget(bar)
                self.profile.setCellWidget(j, 7, cell)

    def build_day(self):
        self.worker = None
        self.conditions = None
        self.pending = QTimer(self)
        self.pending.setSingleShot(True)
        self.pending.setInterval(500)
        self.pending.timeout.connect(self.simulate)
        self.tabs.currentChanged.connect(self.tab_changed)
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSpacing(12)
        self.tabs.addTab(page, "Flight simulator")
        self.model = label("Open or drop an .ork file", "section")
        self.reload_button = button(
            "Reload .ork", lambda: self.load(self.path, simulate=True)
        )
        self.reload_button.setEnabled(False)
        self.motor = QComboBox()
        self.motor.setMinimumWidth(190)
        self.motor.setMaximumWidth(290)
        self.motor.setAccessibleName("Motor configuration")
        self.motor.setPlaceholderText("Select motor configuration")
        self.settings = QComboBox()
        self.settings.setMinimumWidth(180)
        self.settings.setMaximumWidth(250)
        self.settings.setAccessibleName("Run settings")
        self.compare = QCheckBox("Compare weather")
        row(
            layout,
            self.model,
            None,
            label("MOTOR"),
            self.motor,
            label("RUN SETTINGS"),
            self.settings,
            self.reload_button,
        )
        self.motor.currentIndexChanged.connect(self.invalidate)
        self.settings.currentIndexChanged.connect(self.invalidate)
        self.compare.clicked.connect(self.invalidate)
        self.title = label("Choose a saved run", "section")
        self.auto = QCheckBox("Recompute on change")
        self.auto.setChecked(True)
        self.auto.toggled.connect(self.tab_changed)
        self.go = button("Run comparison", self.simulate, True)
        self.start_live = button("Simulate live", self.start_rehearsal)
        self.start_live.setEnabled(False)
        self.stop = button("Cancel", self.cancel_run)
        self.stop.setEnabled(False)
        row(
            layout,
            self.title,
            None,
            self.compare,
            button("Site weather", lambda: self.tabs.setCurrentIndex(1)),
            self.auto,
            self.go,
            self.stop,
            self.start_live,
        )
        self.override_rod = QCheckBox("Override launch rod")
        self.override_rod.setToolTip(
            "Applies to both simulation runs and their live reruns. The project file stays unchanged."
        )
        self.elevation = QDoubleSpinBox()
        self.heading = QDoubleSpinBox()
        for field, lo, hi, value in (
            (self.elevation, 30, 90, 90),
            (self.heading, 0, 359.9, 0),
        ):
            field.setDecimals(1)
            field.setRange(lo, hi)
            field.setValue(value)
            field.setSuffix("°")
            field.setKeyboardTracking(False)
            field.setMinimumWidth(95)
            field.valueChanged.connect(self.invalidate)
        self.heading.setWrapping(True)
        self.elevation.setAccessibleName("Elevation from horizon")
        self.heading.setAccessibleName("Heading clockwise from north")
        self.rod_info = label("Project settings", "section")
        row(
            layout,
            self.override_rod,
            label("ELEVATION FROM HORIZON"),
            self.elevation,
            label("HEADING"),
            self.heading,
            self.rod_info,
            None,
            label("90° vertical   ·   0° N   90° E   180° S   270° W"),
        )
        self.override_rod.toggled.connect(self.invalidate)
        self.context = label("", "caption", True)
        layout.addWidget(self.context)
        self.summary_day = cards(
            layout,
            [
                "AIR DENSITY",
                "SIMULATED PEAK",
                "PEAK CHANGE",
                "TIME TO PEAK",
                "FLIGHT TIME",
            ],
        )
        self.chart = pg.PlotWidget(background="#0c1928")
        self.chart.setLabel("bottom", "Elapsed time", units="s")
        self.chart.setLabel("left", "Altitude above ground", units="m")
        self.chart.showGrid(x=True, y=True, alpha=0.2)
        self.chart.addLegend(offset=(-15, 12), labelTextColor="#d3e7ff")
        self.base = self.chart.plot(
            [], [], pen=pg.mkPen(GRAY, width=2), name="OpenRocket"
        )
        self.day = self.chart.plot(
            [],
            [],
            pen=pg.mkPen(GOLD, width=2.5),
            name="Weather projection",
        )
        self.playback = Playback(self.chart)
        self.attitude = Attitude()
        self.path_view = Trajectory(self.chart, self.playback, self.attitude)
        views = QSplitter(Qt.Horizontal)
        for panel in (self.chart, self.path_view, self.attitude.panel()):
            views.addWidget(panel)
        views.setSizes([580, 340, 320])
        layout.addWidget(views, 1)
        layout.addWidget(self.playback)
        self.message = label("", "notice", True)
        layout.addWidget(self.message)
        layout.addWidget(
            label(
                "OpenRocket 24.12 uses available wind layers   ·   23.09 uses 10 m wind   ·   Temperature and pressure follow the engine atmosphere anchored at the surface",
                wrap=True,
            )
        )
        self.invalidate()

    def tab_changed(self, *_):
        if self.tabs.currentIndex() != 2:
            self.playback.pause()
        if self.tabs.currentIndex() != 2 or not self.auto.isChecked():
            self.pending.stop()
        elif self.go.isEnabled() and self.base.getData()[0] is None:
            self.pending.start()

    def cancel_run(self):
        self.pending.stop()
        if self.worker:
            job, self.worker = self.worker, None
            job.kill()
            self.message.setText("Comparison cancelled.")
            self.go.setEnabled(True)
        self.stop.setEnabled(False)

    def invalidate(self):
        self.start_live.setEnabled(False)
        self.last_result = None
        self.overlay.reference()
        self.cancel_run()
        self.go.setEnabled(False)
        self.playback.reset()
        self.path_view.reset()
        manual = self.override_rod.isChecked()
        self.elevation.setEnabled(manual)
        self.heading.setEnabled(manual)
        rod = (
            {"elevation": self.elevation.value(), "heading": self.heading.value()}
            if manual
            else None
        )
        self.rod_info.setText(self.bearing_label(rod) if manual else "Project settings")
        self.attitude.preview_rod(rod)
        self.base.clear()
        self.day.clear()
        for value in self.summary_day:
            value.setText("—")
        self.context.setText("")
        self.request = None
        self.go.setText(
            "Run comparison" if self.compare.isChecked() else "Run simulation"
        )
        self.day.setVisible(self.compare.isChecked())
        self.title.setText("OPENROCKET   /   SIMULATION")
        index = self.settings.currentData()
        self.from_project.setEnabled(
            index is not None
            and 0 <= index < len(self.runs)
            and bool(self.runs[index].site)
        )
        if not self.design or not self.motor.currentData():
            self.message.setText(
                "Select a motor configuration."
                if self.motor.count()
                else "Open a design with a motor configuration saved in OpenRocket. A saved simulation is optional."
            )
            return
        n = self.settings.currentData()
        name = self.runs[n].name if n is not None else "OpenRocket defaults"
        basic = dict(
            index=n,
            path=self.path,
            name=name,
            config=self.motor.currentData(),
            fingerprint=self.design.fingerprint,
        )
        if rod:
            basic["rod"] = rod
        if not self.compare.isChecked():
            self.request = basic
            self.context.setText(
                "Project conditions only   ·   Enable Compare weather for the selected site and time."
            )
            self.message.setText("Ready to simulate the selected configuration.")
            self.go.setEnabled(True)
            self.tab_changed()
            return
        if not self.snapshot or self.hours.currentIndex() < 0:
            self.message.setText(
                "Fetch or load Site weather, or turn off Compare weather for a project-only run."
            )
            return
        d = self.snapshot["data"]
        v = self.conditions
        try:
            env = weather.environment(v)
        except ValueError as exc:
            self.message.setText(str(exc) + ". Select another hour.")
            return
        self.summary_day[0].setText(fmt(env["density"], " kg/m³", 4))
        self.request = dict(
            **basic,
            site=self.snapshot["site"],
            values=v,
            elevation=d.get("elevation"),
            winds=weather.layers(self.snapshot, self.hours.currentData())[1],
        )
        age = (
            datetime.now(timezone.utc)
            - datetime.fromisoformat(self.snapshot["retrieved"])
        ).total_seconds()
        old = "   ·   Saved data over 1 h old" if age > 3600 else ""
        lat, lon = self.snapshot["site"]
        self.context.setText(
            f"{name}   ·   {self.provider}   ·   {self.hours.currentText()} UTC   ·   {lat:.4f}, {lon:.4f}   ·   Grid {fmt(d.get('elevation'), ' m')} MSL{old}\n"
            + "    /    ".join(
                a + " " + b.text()
                for a, b in zip(
                    ["Air", "RH", "Pressure", "Wind", "From", "Dew"], self.surface
                )
            )
            + "   ·   Moisture from "
            + env["moisture"]
        )
        self.go.setEnabled(True)
        self.message.setText("Ready to compare. Saved results will stay unchanged.")
        self.tab_changed()

    @staticmethod
    def bearing_label(rod):
        if rod["elevation"] == 90:
            return "Vertical"
        compass = "N NNE NE ENE E ESE SE SSE S SSW SW WSW W WNW NW NNW".split()
        return compass[round(rod["heading"] / 22.5) % 16]

    def start_rehearsal(self):
        self.tabs.setCurrentWidget(self.overlay)
        if self.overlay.port.isOpen():
            self.overlay.notice.setText(
                "Stop serial capture before starting a rehearsal."
            )
            return
        self.overlay.demo()

    def simulate(self):
        if not self.request or self.worker:
            return
        self.pending.stop()
        self.playback.pause()
        proc = QProcess(self)
        self.worker = proc
        self.go.setEnabled(False)
        self.stop.setEnabled(True)
        self.message.setText("Running OpenRocket in a separate process…")
        proc.finished.connect(lambda *args: self.completed(proc))
        proc.errorOccurred.connect(
            lambda err: (
                self.completed(proc)
                if err == QProcess.ProcessError.FailedToStart
                else None
            )
        )
        deadline = QTimer(proc)
        deadline.setSingleShot(True)
        deadline.timeout.connect(lambda: self.timeout_worker(proc))
        deadline.start(60000)
        proc.start(sys.executable, ["-B", str(HERE / "engine.py")])
        proc.write(json.dumps(self.request).encode() + b"\n")
        proc.closeWriteChannel()

    def timeout_worker(self, proc):
        if proc is self.worker:
            self.cancel_run()
            self.message.setText("OpenRocket timed out after 60 seconds.")

    def completed(self, proc):
        proc.deleteLater()
        if self.worker is not proc:
            return
        self.worker = None
        self.go.setEnabled(True)
        self.stop.setEnabled(False)
        try:
            output = bytes(proc.readAllStandardOutput()).decode("utf8", "replace")
            if "@@RESULT@@" not in output:
                reason = bytes(proc.readAllStandardError()).decode("utf8", "replace")
                raise ValueError(
                    reason[-280:]
                    or "OpenRocket did not return a result. Check the runtime installation."
                )
            data = json.loads(output.rsplit("@@RESULT@@", 1)[1].splitlines()[0])
            if "error" in data:
                raise ValueError(data["error"])
            if data["config"] != self.request["config"]:
                raise ValueError("Wrong configuration returned")
            self.show_result(data)
        except Exception as exc:
            self.message.setText("Simulation unavailable. " + str(exc))

    def show_result(self, data):
        ref, day = data["reference"], data["forecast"]
        self.base.setData(ref["t"], ref["h"])
        if day:
            self.day.setData(day["t"], day["h"])
        result = day or ref
        if not self.override_rod.isChecked() and result.get("rod"):
            rod = result["rod"]
            for field, key in (
                (self.elevation, "elevation"),
                (self.heading, "heading"),
            ):
                field.blockSignals(True)
                field.setValue(round(rod[key], 1) % 360)
                field.blockSignals(False)
            self.rod_info.setText(
                ("Into wind" if rod["into_wind"] else "Project")
                + " · "
                + self.bearing_label(rod)
            )
        self.overlay.reference(
            result,
            self.file.text()
            + (" / Weather" if day else " / Project")
            + " / "
            + self.motor.currentText(),
            self.request.copy(),
            baseline=ref if day else None,
            xml=self.design.xml,
        )
        self.start_live.setEnabled(True)
        self.chart.enableAutoRange()
        for w, v in zip(
            self.summary_day[1:],
            [
                fmt(result["peak"], " m"),
                f"{day['peak'] - ref['peak']:+.1f} m" if day else "—",
                fmt(result["apogee"], " s"),
                fmt(result["duration"], " s"),
            ],
        ):
            w.setText(v)
        self.playback.reset((ref, day) if day else (ref,))
        self.path_view.reset()
        warnings = [
            prefix + warning
            for prefix, items in [
                ("File · ", data["loadWarnings"]),
                ("Project · ", ref["warnings"]),
                ("Weather · ", day["warnings"] if day else []),
            ]
            for warning in items
        ]
        self.message.setText(
            (day.get("wind_summary", "Archived surface wind") + "   ·   " if day else "")
            + f"Project peak {ref['peak']:.1f} m   ·   "
            + (
                "OpenRocket warnings   /   " + "   ·   ".join(warnings)
                if warnings
                else "No engine warnings."
            )
        )
        self.last_result = data
        self.overlay.pending_context = self.library.context()

    def closeEvent(self, event):
        self.overlay.halt()
        self.overlay.globe.shutdown()
        self.path_view.globe.shutdown()
        self.refresh.stop()
        self.cancel_request()
        proc = self.worker
        self.cancel_run()
        if proc:
            proc.waitForFinished(1500)
        super().closeEvent(event)

    def export(self):
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Save weather including site coordinates",
            "weather.json",
            "JSON (*.json)",
        )
        if path and self.snapshot:
            try:
                Path(path).write_text(
                    json.dumps(self.snapshot, indent=2, allow_nan=False),
                    encoding="utf8",
                )
                self.status.setText("Weather snapshot saved locally.")
            except (ValueError, OSError) as exc:
                self.status.setText(str(exc))

    def restore(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Open saved weather", "", "JSON (*.json)"
        )
        if path:
            try:
                with open(path, "rb") as f:
                    data = weather.parse(f.read(2_000_001))
                self.display(data, "Offline snapshot")
            except Exception as exc:
                self.status.setText(f"Invalid snapshot. {exc}")


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = Console(sys.argv[1] if len(sys.argv) > 1 else None)
    window.show()
    sys.exit(app.exec())
