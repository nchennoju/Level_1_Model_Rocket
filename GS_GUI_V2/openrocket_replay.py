"""Independent, read-only viewer for saved OpenRocket summaries and CSV playback."""
import csv
import gzip
import math
from pathlib import Path
import re
import sys
import time
import xml.etree.ElementTree as ET
import zipfile

from exterior import Exterior, silhouette, attitude_channels
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton,
    QComboBox, QSlider, QFileDialog, QMessageBox, QTableWidget, QTableWidgetItem,
    QHeaderView, QAbstractItemView, QTabWidget, QCheckBox
)


def read_export(path):
    """Accept labelled Time columns, including commented CSV headers."""
    headers = None
    rows = []
    with Path(path).open(encoding='utf-8-sig', newline='') as source:
        for line in source:
            text = line.strip()
            if not text:
                continue
            if headers is None:
                for delimiter in (',', ';', '\t'):
                    names = [x.strip() for x in next(csv.reader(
                        [text.lstrip('#% ').strip()], delimiter=delimiter, skipinitialspace=True))]
                    matches = [i for i, name in enumerate(names) if re.fullmatch(
                        r'(?:time|ts)(?:\s*[\[(](?:s|sec|ms|seconds?)[\])])?', name, re.I)]
                    if len(names) > 1 and matches:
                        headers, column = names, matches[0]
                        scale = .001 if 'ms' in names[column].lower() else 1.
                        break
                continue
            if text.startswith(('#', '%')):
                continue
            fields = next(csv.reader([text], delimiter=delimiter))
            def number(value):
                try:
                    return float(value.replace(',', '.') if delimiter != ',' else value)
                except ValueError:
                    return math.nan
            values = [number(x) for x in fields[:len(headers)]]
            values += [math.nan] * (len(headers) - len(values))
            if math.isfinite(values[column]):
                values[column] *= scale
                rows.append(values)
    if not headers or len(rows) < 2:
        raise ValueError('Choose a CSV with a Time (s) column, column names and at least two data rows.')
    data = np.asarray(rows)
    times = data[:, column]
    if np.any(np.diff(times) < 0) or times[-1] <= times[0]:
        raise ValueError('Choose a single run with increasing times.')
    channels = {}
    for i, name in enumerate(headers):
        if i != column and name and np.isfinite(data[:, i]).any():
            key = name if name not in channels else f'{name} [{i+1}]'
            channels[key] = data[:, i]
    if not channels:
        raise ValueError('No numeric channels found alongside Time.')
    return times, channels


LIMIT = 16 * 1024 * 1024
PROJECT = Path(__file__).resolve().parent.parent


def _read_root(path):
    """Bounded read-only parse. Do not extract any files."""
    path = Path(path)
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            names = [name for name in archive.namelist() if name.lower() == 'rocket.ork']
            if len(names) != 1:
                raise ValueError('Expected one rocket.ork entry in this archive.')
            with archive.open(names[0]) as stream:
                data = stream.read(LIMIT+1)
    else:
        with path.open('rb') as stream:
            compressed = stream.read(2) == bytes([31,139])
        with (gzip.open(path,'rb') if compressed else path.open('rb')) as stream:
            data = stream.read(LIMIT+1)
    if len(data)>LIMIT:
        raise ValueError('This viewer supports project XML up to 16 MiB.')
    if b'\x00' in data or b'<!DOCTYPE' in data.upper() or b'<!ENTITY' in data.upper():
        raise ValueError('Expected plain UTF-8 XML without external declarations.')
    root = ET.fromstring(data.decode('utf-8-sig'))
    if root.tag != 'openrocket':
        raise ValueError('The file is not an OpenRocket project.')
    return root


def read_ork(path):
    return _summary(_read_root(path))


def _summary(root):
    runs = []
    for i, sim in enumerate(root.findall('simulations/simulation'),1):
        result = sim.find('flightdata')
        def field(key):
            if result is None:
                return '—'
            raw = result.get(key, '')
            try:
                return raw if math.isfinite(float(raw)) else '—'
            except ValueError:
                return '—'
        runs.append((sim.findtext('name') or f'Simulation {i}', field('maxaltitude'),
                     field('timetoapogee'),field('flighttime'),len(sim.findall('.//datapoint'))))
    return root.get('creator','Unknown creator'), root.get('version','—'), runs


def text_label(text):
    item = QLabel(text)
    item.setTextFormat(Qt.PlainText)
    item.setWordWrap(True)
    return item


class Replay(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('OpenRocket   /   Saved results')
        self.resize(1090,680)
        self.setMinimumSize(750,430)
        self.setStyleSheet("""
        QWidget {background:#0b1522;color:#e0ecf5;font:10pt 'Segoe UI'}
        QLabel#brand {font:bold 13pt 'Segoe UI';color:#61e6cf}
        QPushButton,QComboBox,QTabBar::tab {background:#1c3149;padding:7px 13px;border-radius:4px}
        QPushButton:hover,QTabBar::tab:selected {background:#24645f}
        QPushButton:disabled {color:#718397}
        QTabWidget::pane {border:1px solid #273e57}
        QTableWidget {background:#101e2e;gridline-color:#263950;border:0}
        QHeaderView::section {background:#1b3048;color:#bcd3e9;border:0;padding:8px}
        """)
        box = QVBoxLayout(self)
        box.setContentsMargins(16,16,16,16)
        bar = QHBoxLayout()
        brand = text_label('OPENROCKET    /    SAVED RESULTS')
        brand.setObjectName('brand')
        bar.addWidget(brand,1)
        self.projects = QComboBox()
        for path in sorted(PROJECT.glob('*.ork')):
            self.projects.addItem(path.name,str(path))
        if self.projects.count():
            bar.addWidget(self.projects)
            quick = QPushButton('View project')
            quick.clicked.connect(lambda: self.try_load(self.projects.currentData()))
            bar.addWidget(quick)
        choose = QPushButton('Open file…')
        choose.clicked.connect(self.choose)
        bar.addWidget(choose)
        box.addLayout(bar)
        self.tabs = QTabWidget()
        box.addWidget(self.tabs,1)
        summary = QWidget()
        layout = QVBoxLayout(summary)
        self.details = text_label('Choose a project or open an .ork file to inspect saved results.')
        layout.addWidget(self.details)
        self.grid = QTableWidget(0,5)
        self.grid.setHorizontalHeaderLabels(['Simulation','Peak altitude (m)','Time to peak (s)',
                                             'Flight time (s)','Data points'])
        self.grid.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.grid.verticalHeader().hide()
        self.grid.verticalHeader().setDefaultSectionSize(46)
        self.grid.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.grid.setSelectionBehavior(QAbstractItemView.SelectRows)
        layout.addWidget(self.grid,1)
        self.note = text_label('This viewer reads existing summaries. It does not run simulations.')
        layout.addWidget(self.note)
        self.tabs.addTab(summary,'Project summaries')
        replay = QWidget()
        layout = QVBoxLayout(replay)
        self.file_name = text_label('Open a CSV with a Time (s) column to start playback.')
        layout.addWidget(self.file_name)
        self.channel = QComboBox()
        self.channel.currentIndexChanged.connect(self.plot)
        layout.addWidget(self.channel)
        self.graph = pg.PlotWidget(background='#112031')
        self.graph.showGrid(x=True,y=True,alpha=.25)
        self.graph.setLabel('bottom','Time',units='s')
        self.line = self.graph.plot(pen=pg.mkPen('#60e1ce',width=2))
        self.cursor = pg.InfiniteLine(angle=90,pen='#ffbb62')
        self.graph.addItem(self.cursor)
        self.dot = pg.ScatterPlotItem(size=9,brush='#ffbb62')
        self.graph.addItem(self.dot)
        layout.addWidget(self.graph,1)
        controls = QHBoxLayout()
        self.play = QPushButton('Play')
        self.play.clicked.connect(self.toggle)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0,100000)
        self.slider.sliderPressed.connect(self.stop)
        self.slider.valueChanged.connect(self.seek)
        self.clock = text_label('—')
        self.clock.setMinimumWidth(235)
        self.play.setEnabled(False)
        self.slider.setEnabled(False)
        controls.addWidget(self.play)
        controls.addWidget(self.slider,1)
        controls.addWidget(self.clock)
        layout.addLayout(controls)
        self.tabs.addTab(replay,'CSV replay')
        tab = QWidget()
        model_box = QVBoxLayout(tab)
        self.model_title = text_label('Choose a project to view its exterior.')
        model_box.addWidget(self.model_title)
        self.model = Exterior()
        model_box.addWidget(self.model,1)
        tools = QHBoxLayout()
        for title,view in [('Home',None),('Side',(0,0,0)),('Upright',(15,-90,0)),('Oblique',(40,-12,-45))]:
            b = QPushButton(title)
            b.clicked.connect(lambda checked=False, pose=view: self.set_view(pose))
            tools.addWidget(b)
        self.spin = QCheckBox('Auto-rotate')
        self.spin.toggled.connect(self.spin_changed)
        tools.addWidget(self.spin)
        tools.addStretch()
        self.follow = QCheckBox('Follow CSV angles')
        self.follow.setEnabled(False)
        self.follow.toggled.connect(self.sync_pose)
        tools.addWidget(self.follow)
        model_box.addLayout(tools)
        self.pose_status = text_label('Open a CSV with recorded angle columns to animate orientation.')
        model_box.addWidget(self.pose_status)
        self.model_slider = QSlider(Qt.Horizontal)
        self.model_slider.setRange(0,100000)
        self.model_slider.sliderPressed.connect(self.stop)
        self.model_slider.valueChanged.connect(self.seek)
        self.model_play = QPushButton('Play')
        self.model_play.clicked.connect(self.toggle)
        self.model_slider.setEnabled(False)
        self.model_play.setEnabled(False)
        self.model_clock = text_label('—')
        model_controls = QHBoxLayout()
        for control in (self.model_play,self.model_slider,self.model_clock):
            model_controls.addWidget(control)
        model_box.addLayout(model_controls)
        self.tabs.addTab(tab,'3D Model')
        self.recorded = {}
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.tabs.currentChanged.connect(self.change_tab)
        self.times = None

    def set_view(self,pose):
        self.spin.setChecked(False)
        self.model.reset()
        if pose:
            self.model.roll,self.model.tilt,self.model.depth = pose
        self.model.update()

    def spin_changed(self):
        if self.spin.isChecked() and self.tabs.currentIndex()==2:
            self.model.spin.start(33)
        else:
            self.model.spin.stop()

    def change_tab(self,index):
        if index==0:
            self.stop()
        self.spin_changed()

    def sync_pose(self):
        angles = []
        labels = []
        if self.times is not None:
            i = max(0,self.times.searchsorted(self.position,side='right')-1)
            for axis in ('roll','pitch','yaw'):
                v = self.recorded[axis][i] if axis in self.recorded else math.nan
                angles.append(float(v) if math.isfinite(v) else 0.)
                labels.append(f'{axis.title()} {v:.1f}°' if math.isfinite(v) else axis.title()+' —')
            prefix = self.file_name.text()+'   /   '
            self.pose_status.setText(prefix+('     '.join(labels) if self.recorded else
                                     'No recorded roll, pitch or yaw columns. Manual view only.'))
        self.model.angles = tuple(angles) if angles and self.follow.isChecked() else (0,0,0)
        self.model.update()

    def choose(self):
        self.stop()
        file,_ = QFileDialog.getOpenFileName(self,'Open saved results',str(PROJECT),
            'OpenRocket projects and exports (*.ork *.csv *.txt *.tsv)')
        if file:
            self.try_load(file)

    def try_load(self,file):
        try:
            self.load(file)
        except (ValueError,OSError,ET.ParseError,zipfile.BadZipFile,EOFError,
                RuntimeError,csv.Error) as exc:
            QMessageBox.warning(self,'Cannot read file',str(exc))

    def load(self,file):
        path = Path(file)
        self.stop()
        if path.suffix.lower()=='.ork':
            root = _read_root(path)
            creator,version,runs = _summary(root)
            self.model.shell,self.model.fins = silhouette(root)
            self.model_title.setText(path.name+'    /    Exterior illustration    ·    Preview colors where paint is unspecified')
            self.set_view(None)
            self.details.setText(f'{path.name}    /    {creator}    /    Format {version}    /    {len(runs)} saved simulations')
            self.grid.setRowCount(len(runs))
            for i,row in enumerate(runs):
                for j,value in enumerate(row):
                    item = QTableWidgetItem(str(value))
                    item.setTextAlignment(Qt.AlignCenter)
                    self.grid.setItem(i,j,item)
            if not runs:
                self.note.setText('No saved simulations found.')
            elif not any(row[-1] for row in runs):
                self.note.setText('No time-series samples are stored in this file. Open a separate time-series CSV for replay.')
            else:
                self.note.setText('This tab shows saved summary values. Replay uses a separately opened CSV.')
            self.tabs.setCurrentIndex(0)
            return
        self.times,self.channels = read_export(file)
        self.file_name.setText(path.name)
        self.channel.blockSignals(True)
        self.channel.clear()
        self.channel.addItems(list(self.channels))
        self.channel.setCurrentText(next((k for k in self.channels if k.lower().startswith('altitude')),next(iter(self.channels))))
        self.channel.blockSignals(False)
        self.position = self.times[0]
        self.recorded = attitude_channels(self.channels)
        self.follow.setEnabled(bool(self.recorded))
        self.follow.setChecked(bool(self.recorded))
        self.model_play.setEnabled(bool(self.recorded))
        self.model_slider.setEnabled(bool(self.recorded))
        self.play.setEnabled(True)
        self.slider.setEnabled(True)
        self.tabs.setCurrentIndex(1)
        self.plot()

    def plot(self):
        key = self.channel.currentText()
        self.line.setData(self.times,self.channels[key],connect='finite')
        self.graph.setXRange(self.times[0],self.times[-1],padding=0)
        self.draw()
        self.graph.enableAutoRange(axis='y')

    def draw(self):
        t = self.position
        i = max(0,self.times.searchsorted(t,side='right')-1)
        y = self.channels[self.channel.currentText()][i]
        self.cursor.setValue(t)
        self.dot.setData([self.times[i]],[y]) if math.isfinite(y) else self.dot.clear()
        self.slider.blockSignals(True)
        self.slider.setValue(round(self.slider.maximum()*(t-self.times[0])/(self.times[-1]-self.times[0])))
        self.slider.blockSignals(False)
        self.model_slider.blockSignals(True)
        self.model_slider.setValue(self.slider.value())
        self.model_slider.blockSignals(False)
        self.model_clock.setText(f'{t:.2f} / {self.times[-1]:.2f} s')
        self.sync_pose()
        value = f'{y:,.3f}' if math.isfinite(y) else '—'
        self.clock.setText(f'{t:.2f} / {self.times[-1]:.2f} s     ·     {value}')

    def seek(self,value):
        self.stop()
        self.position = self.times[0]+(self.times[-1]-self.times[0])*value/self.slider.maximum()
        self.draw()

    def stop(self):
        self.timer.stop()
        self.play.setText('Play')
        self.model_play.setText('Play')

    def toggle(self):
        if self.timer.isActive():
            self.stop()
            return
        if self.position >= self.times[-1]:
            self.position = self.times[0]
        self.origin = time.monotonic()-self.position
        self.play.setText('Pause')
        self.model_play.setText('Pause')
        self.timer.start(40)

    def tick(self):
        self.position = min(self.times[-1],time.monotonic()-self.origin)
        self.draw()
        if self.position >= self.times[-1]:
            self.stop()


if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    viewer = Replay()
    if len(sys.argv)>1:
        viewer.try_load(sys.argv[1])
    viewer.show()
    sys.exit(app.exec())
