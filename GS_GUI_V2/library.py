"""Local, opt-in run archive and descriptive statistics for recorded samples."""
import json
import sqlite3
import zlib
from pathlib import Path
from contextlib import closing

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QTableWidget,
    QTableWidgetItem, QLabel, QPushButton, QHeaderView, QAbstractItemView,
    QInputDialog, QMessageBox, QLineEdit, QTabWidget, QWidget)
from telemetry import CHANNELS, TelemetryPacket

DB = Path(__file__).parent / 'local_data' / 'runs.sqlite3'


def archive(name, source, rows, events, db=DB):
    db.parent.mkdir(exist_ok=True)
    snapshot = [[r.ts, *[getattr(r,k) for k in CHANNELS]] for r in rows]
    blob = zlib.compress(json.dumps([snapshot, events]).encode())
    with closing(sqlite3.connect(db)) as conn, conn:
        conn.execute("""CREATE TABLE IF NOT EXISTS runs (
            id INTEGER PRIMARY KEY, name TEXT, source TEXT, saved TEXT,
            duration REAL, count INTEGER, data BLOB)""")
        conn.execute("INSERT INTO runs VALUES(NULL,?,?,datetime('now','localtime'),?,?,?)",
                     (name,source,rows[-1].ts-rows[0].ts,len(rows),blob))


def catalog(db=DB):
    if not db.exists():
        return []
    with closing(sqlite3.connect(db)) as conn:
        return conn.execute('SELECT id,name,source,saved,duration,count FROM runs ORDER BY id DESC').fetchall()


def restore(key,db=DB):
    with closing(sqlite3.connect(db)) as conn:
        data = conn.execute('SELECT data FROM runs WHERE id=?',(key,)).fetchone()[0]
    samples, events = json.loads(zlib.decompress(data))
    rows = [TelemetryPacket(ts=r[0], **dict(zip(CHANNELS,r[1:]))) for r in samples]
    return rows,events


def table(headers):
    grid = QTableWidget(0,len(headers))
    grid.setHorizontalHeaderLabels(headers)
    grid.setSelectionBehavior(QAbstractItemView.SelectRows)
    grid.setSelectionMode(QAbstractItemView.SingleSelection)
    grid.setEditTriggers(QAbstractItemView.NoEditTriggers)
    grid.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    grid.verticalHeader().hide()
    grid.setStyleSheet('QHeaderView::section{background:#243950;padding:8px;color:#d1e6fd;border:0}')
    return grid


def add_row(grid,fields):
    row = grid.rowCount()
    grid.insertRow(row)
    for i,val in enumerate(fields):
        grid.setItem(row,i,QTableWidgetItem(str(val)))


class Library(QDialog):
    def __init__(self, parent, rows, events, source):
        super().__init__(parent)
        self.result_run = None
        self.setWindowTitle('Run library   /   Analysis')
        self.resize(880,540)
        layout = QVBoxLayout(self)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        self.snapshot = rows
        self.source = source
        self.events = events
        summary = QWidget()
        box = QVBoxLayout(summary)
        box.addWidget(QLabel(f'{source}   /   {len(rows):,} raw samples   ·   Full run, before smoothing'))
        grid = table(['Channel','Count','Minimum','Mean','Maximum','Std. dev.'])
        for key,(name,unit) in CHANNELS.items():
            values = np.asarray([getattr(r,key) for r in rows])
            values = values[np.isfinite(values)]
            if len(values):
                digits = 6 if key in ('lat','lon') else 2
                stats = (values.min(),values.mean(),values.max(),values.std())
                add_row(grid,[f'{name} ({unit})',len(values),*[f'{v:.{digits}f}' for v in stats]])
        box.addWidget(grid)
        store = QPushButton('Archive this run locally')
        store.setEnabled(bool(rows))
        store.clicked.connect(self.save)
        box.addWidget(store)
        self.tabs.addTab(summary,'Run summary')
        saved = QWidget()
        box = QVBoxLayout(saved)
        search = QLineEdit()
        search.setPlaceholderText('Filter by run name or source')
        search.textChanged.connect(self.populate)
        box.addWidget(search)
        self.grid = table(['Run','Source','Saved','Duration','Samples'])
        self.grid.doubleClicked.connect(self.open_selected)
        box.addWidget(self.grid)
        open_run = QPushButton('Replay selected run')
        open_run.clicked.connect(self.open_selected)
        box.addWidget(open_run)
        self.tabs.addTab(saved,'Local library')
        self.populate()

    def save(self):
        name,ok = QInputDialog.getText(self,'Archive','Run name')
        if ok and name.strip():
            try:
                archive(name.strip(),self.source,self.snapshot,self.events)
            except (sqlite3.Error,OSError) as exc:
                QMessageBox.warning(self,'Could not save',str(exc))
                return
            self.populate()
            self.tabs.setCurrentIndex(1)

    def populate(self, query=''):
        self.keys = []
        self.grid.setRowCount(0)
        try:
            entries = catalog()
        except sqlite3.Error as exc:
            QMessageBox.warning(self,'Cannot read library',str(exc))
            return
        for key,name,src,date,seconds,n in entries:
            if query.casefold() in (name+' '+src).casefold():
                add_row(self.grid,[name,src,date,f'{seconds:.2f} s',n])
                self.keys.append(key)
        if self.keys:
            self.grid.selectRow(0)

    def open_selected(self,*args):
        row = self.grid.currentRow()
        if row>=0:
            try:
                self.result_run = restore(self.keys[row])
            except (sqlite3.Error,ValueError,TypeError,IndexError,zlib.error) as exc:
                QMessageBox.warning(self,'Cannot load run',str(exc))
                return
            self.accept()
