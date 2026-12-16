"""Library UI for local and portable Mission Control files."""

from datetime import datetime
from pathlib import Path
import hashlib

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QLineEdit,
    QLabel,
    QPushButton,
    QFileDialog,
    QHeaderView,
    QTableWidget,
    QTableWidgetItem,
    QAbstractItemView,
    QPlainTextEdit,
    QComboBox,
    QSplitter,
)
import missions
import pyqtgraph as pg


def label(value, role="caption"):
    w = QLabel(value)
    w.setTextFormat(Qt.PlainText)
    w.setObjectName(role)
    w.setWordWrap(True)
    return w


def button(value, fn, primary=False):
    w = QPushButton(value)
    w.clicked.connect(lambda: fn())
    if primary:
        w.setObjectName("primary")
    return w


def line(box, *items):
    row = QHBoxLayout()
    for item in items:
        if item is None:
            row.addStretch()
        else:
            row.addWidget(item)
    box.addLayout(row)


def display_time(s):
    return datetime.fromisoformat(s).astimezone().strftime("%Y-%m-%d  %H:%M")


class Library(QWidget):
    def __init__(self, console):
        super().__init__()
        self.w = console
        self.folder = missions.directory()
        self.entries = []
        self.visible = []
        layout = QVBoxLayout(self)
        layout.setSpacing(12)
        self.total = label("LOCAL ARCHIVE", "section")
        self.query = QLineEdit()
        self.query.setPlaceholderText("Search names, notes, models, motors or dates")
        self.query.setClearButtonEnabled(True)
        self.filter = QComboBox()
        self.filter.addItems(["All missions", "Plans", "Flights"])
        line(
            layout,
            self.total,
            self.query,
            self.filter,
            button("Refresh", self.refresh),
            button("Import .mission", self.import_file),
        )
        split = QSplitter(Qt.Horizontal)
        layout.addWidget(split, 1)
        left = QWidget()
        body = QVBoxLayout(left)
        body.setContentsMargins(0, 0, 10, 0)
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(
            ["Mission", "Source", "Saved locally", "Duration", "Peak"]
        )
        head = self.table.horizontalHeader()
        head.setSectionResizeMode(QHeaderView.ResizeToContents)
        head.setSectionResizeMode(0, QHeaderView.Stretch)
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(40)
        self.table.setShowGrid(False)
        body.addWidget(self.table, 1)
        self.preview = pg.PlotWidget(background="#101f30")
        self.preview.setMaximumHeight(155)
        self.preview.setMinimumHeight(105)
        self.preview.setMouseEnabled(x=False, y=False)
        self.preview.setMenuEnabled(False)
        self.preview.showGrid(x=True, y=True, alpha=0.15)
        self.preview.setLabel("bottom", "Elapsed", units="s")
        self.preview.setLabel("left", "Altitude", units="m")
        self.trace = self.preview.plot()
        body.addWidget(self.preview)
        self.detail = label("", "caption")
        body.addWidget(self.detail)
        self.open = button("Open mission", self.open_selected, True)
        self.export = button("Export .mission", self.export_file)
        self.validate = button("Validate flight", self.validate_selected)
        line(body, self.open, self.validate, self.export, None)
        split.addWidget(left)
        editor = QWidget()
        form = QVBoxLayout(editor)
        form.setContentsMargins(14, 4, 0, 4)
        form.setSpacing(12)
        form.addWidget(label("NEW SNAPSHOT", "section"))
        self.current = label("", "caption")
        form.addWidget(self.current)
        self.name = QLineEdit()
        self.name.setMaxLength(100)
        self.name.setPlaceholderText("Mission name")
        self.name.setAccessibleName("Mission name")
        form.addWidget(self.name)
        self.notes = QPlainTextEdit()
        self.notes.setAccessibleName("Mission notes")
        self.notes.setPlaceholderText("Flight notes, test goals, observations…")
        form.addWidget(self.notes, 1)
        form.addWidget(
            label(
                "Save the current design and settings, or archive the active flight with its original plan and samples through the current frame. Each save creates a new entry."
            )
        )
        self.plan = button("Save plan", lambda: self.save(False), True)
        self.flight = button("Archive flight", lambda: self.save(True))
        line(form, self.plan, self.flight)
        self.feedback = label("", "notice")
        form.addWidget(self.feedback)
        split.addWidget(editor)
        split.setSizes([795, 365])
        layout.addWidget(
            label(
                "Private local files   /   Exports may include model data, GPS coordinates, weather and telemetry.",
                "notice",
            )
        )
        location = label(str(self.folder))
        location.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(location)
        self.table.itemSelectionChanged.connect(self.describe)
        self.table.cellDoubleClicked.connect(lambda *_: self.open_selected())
        self.query.textChanged.connect(self.populate)
        self.filter.currentIndexChanged.connect(self.populate)

    def context(self):
        w = self.w
        if not w.design or not w.motor.currentData():
            raise ValueError("Select a model and motor configuration first.")
        if w.compare.isChecked() and not w.snapshot:
            raise ValueError("Load weather or turn off Compare weather first.")
        plan = dict(
            config=w.motor.currentData(),
            index=w.settings.currentData(),
            file=w.file.text(),
            fingerprint=w.design.fingerprint,
            site=[w.lat.text(), w.lon.text()],
            hour=w.hours.currentData(),
            compare=w.compare.isChecked(),
            rod=(w.request or {}).get("rod"),
        )
        return plan, w.design, w.snapshot, w.last_result

    def view(self):
        w = self.w
        o = w.overlay
        return dict(
            map=w.path_view.globe.mode.currentIndex(),
            liveMap=o.globe.mode.currentIndex(),
            plan=o.plan.isChecked(),
            channel=o.view.currentIndex(),
            altitude_mode=o.altitude_mode.currentIndex(),
            attitude_mode=o.attitude.filter.currentIndex(),
            sim_attitude_mode=w.attitude.filter.currentIndex(),
            angle=w.path_view.angle.value(),
            liveAngle=o.angle.value(),
            speed=o.speed.currentIndex(),
            simSpeed=w.playback.speed.currentIndex(),
            history=o.window.value(),
            ahead=o.horizon.value(),
            landing=o.landing.isChecked(),
            correct=o.correct.isChecked(),
            mc=o.mc.isChecked(),
            sensors=o.sensor_settings(),
            **o.options(),
        )

    def restore_view(self, v):
        w = self.w
        o = w.overlay
        for field, key in (
            (w.path_view.globe.mode, "map"),
            (o.globe.mode, "liveMap"),
            (o.view, "channel"),
            (o.speed, "speed"),
            (w.playback.speed, "simSpeed"),
        ):
            field.setCurrentIndex(int(v[key]))
        for field, key in (
            (w.path_view.angle, "angle"),
            (o.angle, "liveAngle"),
            (o.window, "history"),
            (o.horizon, "ahead"),
        ):
            field.setValue(int(v[key]))
        o.altitude_mode.setCurrentIndex(v.get("altitude_mode", 0))
        o.attitude.filter.setCurrentIndex(v.get("attitude_mode", 0))
        w.attitude.filter.setCurrentIndex(v.get("sim_attitude_mode", 0))
        o.restore_sensors(v.get("sensors"))
        for field, key in (
            (o.wind, "wind"),
            (o.gust, "gust"),
            (o.tolerance, "tolerance"),
        ):
            field.setValue(v[key])
        for field, key in (
            (o.plan, "plan"),
            (o.landing, "landing"),
            (o.correct, "correct"),
            (o.mc, "mc"),
        ):
            field.setChecked(v[key])

    def refresh(self):
        self.entries, skipped = missions.catalog(self.folder)
        self.populate()
        w = self.w
        if not self.name.text().strip():
            self.name.setText(
                (Path(w.file.text()).stem if w.design else "Flight")
                + " · "
                + datetime.now().strftime("%b %d %H%M")
            )
        self.current.setText(
            (
                w.file.text() + "   /   " + w.motor.currentText()
                if w.design
                else "No model loaded"
            )
            + "\n"
            + (
                w.overlay.source
                + "   /   "
                + str(len(w.overlay.track.rows))
                + " samples"
                if w.overlay.track
                else "No active flight"
            )
        )
        self.feedback.setText(f"{skipped} unreadable files skipped." if skipped else "")

    def populate(self, *_):
        query = self.query.text().lower().split()
        kind = self.filter.currentIndex()
        self.visible = []
        for path, m in self.entries:
            if kind and kind != (2 if m["count"] else 1):
                continue
            fields = " ".join(
                [m[k] for k in ("name", "source", "model", "motor", "notes")]
                + [display_time(m["saved"])]
            ).lower()
            if all(term in fields for term in query):
                self.visible.append((path, m))
        self.total.setText(f"LOCAL   /   {len(self.visible)} OF {len(self.entries)}")
        t = self.table
        t.blockSignals(True)
        t.setRowCount(0)
        t.setRowCount(len(self.visible))
        for i, (_, m) in enumerate(self.visible):
            vals = [
                m["name"],
                m["source"],
                display_time(m["saved"]),
                f"{m['duration']:.1f} s" if m["duration"] is not None else "—",
                f"{m['peak']:.1f} m" if m["peak"] is not None else "—",
            ]
            for j, val in enumerate(vals):
                item = QTableWidgetItem(val)
                item.setToolTip(val)
                t.setItem(i, j, item)
        if self.visible:
            t.setCurrentCell(0, 0)
        t.blockSignals(False)
        self.describe()

    def describe(self):
        i = self.table.currentRow()
        selected = 0 <= i < len(self.visible)
        self.preview.hide()
        self.open.setEnabled(selected)
        self.export.setEnabled(selected)
        self.validate.setEnabled(bool(selected and self.visible[i][1]["count"]))
        if not selected:
            self.detail.setText(
                "No matches."
                if self.entries
                else "No saved missions yet. Save a plan or archive a flight to get started."
            )
            return
        _, m = self.visible[i]
        if m.get("preview"):
            self.trace.setData(
                *zip(*m["preview"]),
                pen=pg.mkPen("#49c5ff" if m["count"] else "#ffd166", width=2),
            )
            self.preview.show()
            self.preview.enableAutoRange()
        info = f"{m['model']}   /   {m['motor']}   /   {m['count']:,} samples"
        if "weather.json" in m["hashes"]:
            info += "   /   Weather saved"
        self.detail.setText(
            info + "\n" + (m["notes"].replace("\n", " ")[:190] or "No notes")
        )

    def save(self, flight):
        try:
            o = self.w.overlay
            if flight and (not o.track or not o.track.rows):
                raise ValueError("Start or open a recording in Live overlay first.")
            notes = self.notes.toPlainText()
            if len(notes) > 8000:
                raise ValueError("Keep notes under 8,000 characters.")
            context = o.flight_context if flight else self.context()
            session = o.session_document() if flight else None
            if session and "frames" in o.track.ref:
                session["source"] = o.track.ref.get(
                    "original_source", session["source"]
                )
                session["samples"] = o.queue
                if o.truth is not None:
                    session["truth"] = o.truth.data.tolist()
                session["frames"] = o.track.ref["frames"]
            missions.save(
                self.folder, self.name.text(), notes, self.view(), context, session
            )
            self.query.clear()
            self.filter.setCurrentIndex(0)
            self.refresh()
            self.feedback.setText("Flight archived." if flight else "Plan saved.")
        except Exception as exc:
            self.feedback.setText(str(exc))

    def import_file(self):
        file, _ = QFileDialog.getOpenFileName(
            self, "Import a mission", "", "Mission (*.mission)"
        )
        if file:
            self.open_path(Path(file))

    def validate_selected(self):
        path, _ = self.visible[self.table.currentRow()]
        self.w.tabs.setCurrentWidget(self.w.validation)
        self.w.validation.files.setCurrentIndex(self.w.validation.files.findData(str(path)))
        self.w.validation.load(path)

    def open_selected(self):
        if self.table.currentRow() >= 0:
            self.open_path(self.visible[self.table.currentRow()][0])

    def export_file(self):
        i = self.table.currentRow()
        if i < 0:
            return
        file, _ = QFileDialog.getSaveFileName(
            self, "Export private mission", "flight.mission", "Mission (*.mission)"
        )
        if file:
            try:
                path = Path(file)
                if path.suffix.lower() != ".mission":
                    path = Path(file + ".mission")
                if path.parent.resolve() == self.folder.resolve():
                    raise ValueError("Choose a destination outside the library.")
                missions.transfer(self.visible[i][0], path)
                self.feedback.setText("Exported " + str(path))
            except Exception as exc:
                self.feedback.setText(str(exc))

    def open_path(self, path):
        w = self.w
        o = w.overlay
        try:
            if o.port.isOpen():
                raise ValueError("Stop serial capture before opening a mission.")
            if path.parent.resolve() != self.folder.resolve():
                with path.open("rb") as f:
                    key = hashlib.file_digest(f, "sha256").hexdigest()
                target = self.folder / (key + ".mission")
                if not target.exists():
                    missions.transfer(path, target)
                path = target
            meta, snapshot, result, session = missions.unpack(path)
            plan = meta["plan"]
            if plan:
                if o.queue and o.timer.isActive():
                    o.toggle()
                w.pending.stop()
                w.site_changed()
                w.load(path)
                w.file.setText(plan["file"])
                w.reload_button.setEnabled(False)
                w.settings.setCurrentIndex(
                    w.settings.findData(plan["index"])
                    if plan["index"] is not None
                    else w.settings.count() - 1
                )
                w.motor.setCurrentIndex(w.motor.findData(plan["config"]))
                w.override_rod.setChecked(bool(plan["rod"]))
                if plan["rod"]:
                    w.elevation.setValue(plan["rod"]["elevation"])
                    w.heading.setValue(plan["rod"]["heading"])
                w.set_site(plan["site"])
                if snapshot:
                    w.display(snapshot, "Mission snapshot")
                    w.hours.setCurrentIndex(w.hours.findData(plan["hour"]))
                w.compare.setChecked(plan["compare"])
                w.invalidate()
                if result:
                    w.show_result(result)
                elif session:
                    o.pending_xml = w.design.xml
            self.name.setText(meta["name"])
            self.notes.setPlainText(meta["notes"])
            if session:
                ref, rows = session
                o.start(ref, rows, "SESSION")
                if o.timer.isActive():
                    o.toggle()
                o.flight_context = self.context() if plan else None
                o.notice.setText(
                    "Archived "
                    + meta["source"]
                    + "   /   Press Play to replay the recording."
                )
                w.tabs.setCurrentWidget(o)
            else:
                w.tabs.setCurrentIndex(2)
            self.restore_view(meta["view"])
            w.status.setText("Opened mission · " + meta["name"])
            return True
        except Exception as exc:
            self.feedback.setText(str(exc))
            w.status.setText("Could not open mission · " + str(exc))
            return False
