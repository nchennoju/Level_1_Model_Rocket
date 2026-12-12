"""Mission Control V2. Only the built-in animation has comparison overlays."""
import bisect
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import pyqtgraph as pg
from PySide6.QtCore import Slot, Qt, QTimer, QUrl, QSettings, QIODevice
from PySide6.QtGui import QAction
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QDockWidget, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QComboBox, QCheckBox, QDialog, QFormLayout, QSpinBox,
    QDialogButtonBox, QFileDialog, QSlider, QToolBar, QMessageBox, QStackedWidget,
    QListWidget, QMenu, QSizePolicy, QToolButton)
from PySide6.QtWebEngineWidgets import QWebEngineView
from earth_view import EarthView
from instruments import Trace, Attitude, pretty, BG, CYAN, GOLD, PINK
from telemetry import DisplayFilter, demo_run, demo_overlay, read_run, export_run, decode

ROOT = Path(__file__).resolve().parent
STYLE = """
QMainWindow, QDialog, QWidget { background: #0b1522; color: #dce9f4; font: 10pt 'Segoe UI'; }
QDockWidget::title { background: #192b40; padding: 8px 10px; color: #b6cede; }
QMainWindow::separator { background: #26394e; width: 5px; height: 5px; }
QMainWindow::separator:hover {background: #55dccb}
QToolBar {border:0; spacing:6px; padding:7px; background:#101d2c}
QToolBar QLabel {background:transparent; padding: 0 5px}
QLabel#brand {font: bold 12pt 'Segoe UI';color:#66e7d5; padding-right:14px}
QLabel#number {font: bold 13pt Consolas;color:#66e7d5}
QLabel#muted {color:#9bb1ca;font: 9pt 'Segoe UI'}
QLabel#status {background:#143938; color:#7aeed5; font:bold 10pt Consolas; padding:6px 10px;border-radius:5px}
QPushButton,QToolButton,QComboBox,QSpinBox {
 background:#192c42;border:1px solid #2c415b;border-radius:5px; padding:5px 9px; min-height:18px}
QPushButton:hover,QComboBox:hover,QToolButton:hover {background:#28415d}
QPushButton:checked,QPushButton#primary {background:#58dfc9; color:#081924; font-weight:bold}
QPushButton:disabled,QComboBox:disabled {color:#6b829c;background:#122030}
QComboBox QAbstractItemView,QMenu {background:#152338;selection-background-color:#27435d}
QMenu::item {padding:7px 20px}
QMenu::item:selected {background:#26506a}
QSlider::groove:horizontal{height:5px;background:#31465f;border-radius:2px}
QSlider::sub-page:horizontal{background:#50d8c9;border-radius:2px}
QSlider::handle:horizontal{background:#e7fffc;width:14px;margin:-5px 0;border-radius:7px}
QListWidget {border:0; color:#aec4db; font:10pt Consolas}
QListWidget::item{padding:4px}
QStatusBar {background:#101d2c;color:#93a9c3}
"""


def button(text, slot):
    item = QPushButton(text)
    item.clicked.connect(slot)
    return item


def label(text='', style='muted'):
    item = QLabel(text)
    item.setObjectName(style)
    return item


def combo(values, selected=0):
    item = QComboBox()
    item.addItems(list(values))
    item.setCurrentIndex(selected)
    return item


def panel(horizontal=False):
    widget = QWidget()
    layout = (QHBoxLayout if horizontal else QVBoxLayout)(widget)
    layout.setContentsMargins(9,8,9,8)
    layout.setSpacing(7)
    return widget, layout


def spring():
    spacer = QWidget()
    spacer.setStyleSheet('background:transparent')
    spacer.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Preferred)
    return spacer


class Console(QMainWindow):
    def __init__(self, offline=False, prefs=None):
        super().__init__()
        self.setWindowTitle('Mission Control   /   V2')
        self.resize(1530,940)
        self.settings = prefs or QSettings('L1Dashboard','ConsoleV2')
        self.earth = EarthView()
        self.web = None
        self.last_sim_fit = None
        self.port = None
        self.unsaved = False
        self.sim = None
        self.rows, self.display, self.times = [], [], []
        self.index, self.playing = 0, False
        self.raw_filter = DisplayFilter()
        self.traces, self.docks = [], []
        self.config = dict(staged=True, noise=1, drag=True, gusts=True, max_mph=20, seed=42)
        self.order, self.history = 2, 5
        self.events = []
        self.make_bars()
        self.make_center()
        self.make_docks()
        self.layout_default = self.saveState()
        if self.settings.contains('layout'):
            self.restoreGeometry(self.settings.value('geometry'))
            self.restoreState(self.settings.value('layout'))
        self.timer = QTimer(self)
        self.timer.timeout.connect(lambda: self.tick())
        self.timer.start(40)
        self.new_sim()
        if not offline:
            self.show_globe()
        self.statusBar().showMessage('Ready   /   Space to play or pause   ·   Drag panel titles to undock   ·   Double-click to restore')

    def make_bars(self):
        bar = QToolBar()
        bar.setObjectName('sourceToolbar')
        bar.setMovable(False)
        self.addToolBar(bar)
        bar.addWidget(label('◈   MISSION CONTROL   /   02','brand'))
        bar.addWidget(button('Simulation',self.configure_sim))
        bar.addWidget(button('Signal lab',self.open_signal_lab))
        bar.addWidget(button('Open CSV',self.open_csv))
        self.live = button('Serial',self.toggle_serial)
        bar.addWidget(self.live)
        bar.addWidget(button('OpenRocket ↗',self.launch_export))
        bar.addWidget(button('Save CSV', self.save_run))
        bar.addWidget(button('Library',self.library))
        bar.addWidget(spring())
        self.source = label('SIMULATION','status')
        bar.addWidget(self.source)
        self.panels = QMenu(self)
        views = QToolButton()
        views.setText('Panels')
        views.setMenu(self.panels)
        views.setPopupMode(QToolButton.InstantPopup)
        bar.addWidget(views)
        bar.addWidget(button('Reset layout',self.reset_layout))
        self.addToolBarBreak()
        strip = QToolBar()
        strip.setObjectName('metricsToolbar')
        strip.setMovable(False)
        self.addToolBar(strip)
        self.stats = []
        for title in ('ALTITUDE','SPEED','SIGNAL','RATE','SAMPLES'):
            strip.addWidget(label(title))
            number = label('—','number')
            strip.addWidget(number)
            self.stats.append(number)
            strip.addWidget(spring())
        strip.addWidget(label('Smoothing'))
        self.level = combo(DisplayFilter.levels,2)
        self.level.setCurrentText(self.settings.value('level','Balanced'))
        self.level.currentIndexChanged.connect(self.refilter)
        strip.addWidget(self.level)
        foot = QToolBar()
        foot.setObjectName('timelineToolbar')
        foot.setMovable(False)
        self.addToolBar(Qt.BottomToolBarArea,foot)
        self.restart = button('↶ Start',self.rewind)
        self.play = button('▶   Play', self.toggle)
        self.play.setObjectName('primary')
        self.play.setMinimumWidth(96)
        self.clock = label('T+ 00:00.00','number')
        self.slider = QSlider(Qt.Horizontal)
        self.slider.sliderPressed.connect(self.pause)
        self.slider.valueChanged.connect(self.slider_change)
        self.speed = combo(['0.25×','0.5×','1×','2×','5×','10×'],2)
        self.speed.currentIndexChanged.connect(self.reanchor)
        self.total = label()
        for item in (self.restart,self.play,self.clock,self.slider,self.total,self.speed,
                     button('Bookmark',self.bookmark)):
            foot.addWidget(item)
        hotkey = QAction(self)
        hotkey.setShortcut('Space')
        hotkey.triggered.connect(self.toggle)
        self.addAction(hotkey)

    def make_center(self):
        center, layout = panel()
        self.setCentralWidget(center)
        self.views = QStackedWidget()
        self.track = pg.PlotWidget(background=BG)
        self.track.setAspectLocked(True)
        self.track.showGrid(x=True,y=True,alpha=.3)
        self.track.setLabel('bottom','Longitude',units='°')
        self.track.setLabel('left','Latitude',units='°')
        self.line = self.track.plot(pen=pg.mkPen(CYAN,width=3))
        self.dot = pg.ScatterPlotItem(size=11,brush=CYAN)
        self.track.addItem(self.dot)
        self.views.addWidget(self.track)
        nav = QHBoxLayout()
        self.map_mode = label('GROUND TRACK')
        nav.addWidget(self.map_mode)
        nav.addStretch()
        nav.addWidget(button('3D Earth',self.show_globe))
        nav.addWidget(button('Ground track',self.show_track))
        nav.addWidget(button('Recenter',self.focus_map))
        self.expand = button('Expand',self.toggle_focus)
        nav.addWidget(self.expand)
        layout.addLayout(nav)
        layout.addWidget(self.views,1)
        self.coords = label()
        layout.addWidget(self.coords)
        self.guide = label()
        self.guide.setWordWrap(True)
        layout.addWidget(self.guide)
        self.preview_bar, controls = panel(horizontal=True)
        controls.setContentsMargins(0,0,0,0)
        caption = label('Pink preview')
        caption.setStyleSheet(f'color:{PINK}')
        controls.addWidget(caption)
        self.preview_range = QSlider(Qt.Horizontal)
        self.preview_range.setRange(0,240)
        self.preview_range.setValue(self.settings.value('sceneTenths',30,type=int))
        self.preview_range.setPageStep(10)
        self.preview_range.setAccessibleName('Staged animation preview in tenths of a second')
        self.preview_range.setToolTip('Scripted look-ahead. Zero hides pink. To ground always ends at the fixed demo landing point.')
        self.preview_range.setStyleSheet(f'QSlider::sub-page:horizontal {{background:{PINK}}}')
        controls.addWidget(self.preview_range,1)
        self.preview_readout = label()
        self.preview_readout.setMinimumWidth(58)
        controls.addWidget(self.preview_readout)
        controls.addWidget(button('To ground',lambda: self.preview_range.setValue(240)))
        self.preview_range.valueChanged.connect(self.draw)
        layout.addWidget(self.preview_bar)

    def show_globe(self):
        if self.web is None:
            try:
                url = self.earth.open()
                self.web = QWebEngineView()
                self.web.setMinimumSize(240,200)
                self.views.addWidget(self.web)
                self.web.load(QUrl(url))
            except OSError as exc:
                self.statusBar().showMessage(str(exc))
                return
        self.map_mode.setText('EARTH   /   CESIUM')
        self.views.setCurrentWidget(self.web)

    def show_track(self):
        self.map_mode.setText('GROUND TRACK   /   OFFLINE')
        self.views.setCurrentWidget(self.track)

    def focus_map(self):
        if self.views.currentWidget() == self.track:
            self.track.enableAutoRange()
        elif self.web:
            self.web.page().runJavaScript("document.querySelector('#center')?.click()")

    def toggle_focus(self):
        if getattr(self, 'previous_docks', None) is not None:
            for dock,visible in zip(self.docks,self.previous_docks):
                dock.setVisible(visible)
            self.previous_docks = None
            self.expand.setText('Expand')
        else:
            self.previous_docks = [not d.isHidden() for d in self.docks]
            for dock in self.docks:
                dock.hide()
            self.expand.setText('Restore')

    def dock(self, title, area, content):
        item = QDockWidget(title,self)
        item.setObjectName(title)
        item.setWidget(content)
        self.addDockWidget(area,item)
        self.panels.addAction(item.toggleViewAction())
        self.docks.append(item)
        return item

    def make_docks(self):
        widget, layout = panel()
        self.chart_layout = QVBoxLayout()
        layout.addLayout(self.chart_layout,1)
        self.plus = button('+   Add chart',self.add_chart)
        layout.addWidget(self.plus)
        left = self.dock('01    TELEMETRY',Qt.LeftDockWidgetArea,widget)
        keys = self.settings.value('channels',['alt_m','spd_mps'],type=list)
        for key in keys[:4] or ['alt_m']:
            self.add_chart(key)
        widget, layout = panel()
        self.body = Attitude()
        layout.addWidget(self.body,1)
        self.angles = label()
        self.angles.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.angles)
        right = self.dock('02    ATTITUDE',Qt.RightDockWidgetArea,widget)
        self.log = QListWidget()
        self.log.setMinimumHeight(68)
        self.log.itemDoubleClicked.connect(self.jump_event)
        events = self.dock('03    EVENTS   /   Double-click to seek',Qt.BottomDockWidgetArea,self.log)
        self.setCorner(Qt.BottomLeftCorner,Qt.LeftDockWidgetArea)
        self.setCorner(Qt.BottomRightCorner,Qt.RightDockWidgetArea)
        self.resizeDocks([left,right],[360,310],Qt.Horizontal)
        self.resizeDocks([events],[125],Qt.Vertical)

    def reset_layout(self):
        self.previous_docks = None
        self.expand.setText('Expand')
        self.restoreState(self.layout_default)
        for item in self.docks:
            item.setFloating(False)
            item.show()
        self.resizeDocks(self.docks[:2],[355,310],Qt.Horizontal)

    def add_chart(self, key=None):
        if len(self.traces)>=4:
            return
        if not key:
            used = [t.combo.currentData() for t in self.traces]
            key = next(k for k in ('alt_m','spd_mps','roll','pitch','yaw') if k not in used)
        trace = Trace(key)
        self.chart_layout.addWidget(trace)
        self.traces.append(trace)
        trace.changed.connect(self.draw)
        trace.remove.connect(self.drop_chart)
        self.plus.setEnabled(len(self.traces)<4)
        if self.rows:
            self.draw()

    def drop_chart(self, trace):
        if len(self.traces)>1:
            self.traces.remove(trace)
            trace.deleteLater()
            self.plus.setEnabled(True)

    def allow_replace(self):
        if not self.unsaved:
            return True
        answer = QMessageBox.question(self,'Unsaved serial samples',
            'Discard the unsaved serial buffer? Choose No to keep it and save a CSV.',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        return answer == QMessageBox.Yes

    def open_signal_lab(self):
        from signal_lab import SignalLab
        if not hasattr(self, 'signal_lab'):
            self.signal_lab = SignalLab(self)
        self.signal_lab.showNormal()
        self.signal_lab.raise_()
        self.signal_lab.activateWindow()

    def configure_sim(self):
        dialog = QDialog(self)
        dialog.setWindowTitle('Simulation   /   animated demo')
        fields = QFormLayout(dialog)
        profile = combo(['Boost / Coast / Parachute', 'Classic arc'],0 if self.config['staged'] else 1)
        fields.addRow('Animation',profile)
        noise = combo(['Off','Normal','High'],[0,1,3].index(self.config['noise']))
        gusts = QCheckBox('Random intermittent gusts')
        gusts.setChecked(self.config['gusts'])
        drag = QCheckBox('Air resistance effect')
        drag.setChecked(self.config['drag'])
        def spin(n,a,b):
            item = QSpinBox()
            item.setRange(a,b)
            item.setValue(n)
            return item
        seed = spin(self.config['seed'],0,999999)
        wind = spin(self.config['max_mph'],0,60)
        wind.setEnabled(gusts.isChecked())
        gusts.toggled.connect(wind.setEnabled)
        order = combo(['Baseline only','Velocity','Acceleration','Jerk'],self.order)
        history = spin(self.history,1,24)
        def mode_changed():
            order.setEnabled(profile.currentIndex()==1)
            history.setEnabled(profile.currentIndex()==1)
        profile.currentIndexChanged.connect(mode_changed)
        mode_changed()
        for name,item in [('Sensor noise',noise),('Weather',gusts),('Gust limit (mph)',wind),
                          ('Effects',drag),('Random seed',seed),('Altitude comparison',order),
                          ('History (s)',history)]:
            fields.addRow(name,item)
        fields.addRow(label('24 s animation  ·  Staged paths are scripted previews.'))
        controls = QDialogButtonBox(QDialogButtonBox.Ok|QDialogButtonBox.Cancel)
        controls.button(QDialogButtonBox.Ok).setText('Load demo')
        controls.accepted.connect(dialog.accept)
        controls.rejected.connect(dialog.reject)
        fields.addRow(controls)
        if dialog.exec() and self.allow_replace():
            self.config = dict(staged=profile.currentIndex()==0,noise=[0,1,3][noise.currentIndex()],seed=seed.value(),
                               gusts=gusts.isChecked(),max_mph=wind.value(),drag=drag.isChecked())
            self.order,self.history = order.currentIndex(),history.value()
            self.new_sim()

    def new_sim(self):
        sim,rows = demo_run(self.config)
        self.load(rows,'SIMULATION',sim)

    def library(self):
        from library import Library
        self.pause()
        events = [(index,self.log.item(n).text()) for n,index in enumerate(self.events)]
        dialog = Library(self,list(self.rows),events,self.source.text())
        if dialog.exec() and dialog.result_run and self.allow_replace():
            rows,events = dialog.result_run
            self.load(rows,'ARCHIVE')
            for index,text in events:
                if 0<=index<len(rows):
                    self.events.append(index)
                    self.log.addItem(text)

    def launch_export(self):
        try:
            subprocess.Popen([sys.executable,str(ROOT/'openrocket_replay.py')],
                             creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        except OSError as exc:
            QMessageBox.warning(self,'OpenRocket CSV replay',str(exc))

    def open_csv(self):
        path,_ = QFileDialog.getOpenFileName(self,'Dashboard recording','','CSV (*.csv)')
        if not path:
            return
        try:
            rows = read_run(path)
        except (ValueError,TypeError,OSError) as exc:
            QMessageBox.warning(self,'Cannot load recording',str(exc))
            return
        if not self.allow_replace():
            return
        self.load(rows,'REPLAY')
        self.log_event(Path(path).name)

    def save_run(self):
        if not self.rows:
            self.statusBar().showMessage('No samples to save')
            return
        path,_ = QFileDialog.getSaveFileName(self,'Export raw samples','run.csv','CSV (*.csv)')
        if path:
            try:
                export_run(path,self.rows)
                self.unsaved = False
                self.log_event('Saved '+Path(path).name)
            except OSError as exc:
                QMessageBox.warning(self,'Save CSV',str(exc))

    def toggle_serial(self):
        if self.port:
            self.end_serial()
            return
        dialog = QDialog(self)
        dialog.setWindowTitle('Serial telemetry   /   receive only')
        fields = QFormLayout(dialog)
        ports = combo([p.portName() for p in QSerialPortInfo.availablePorts()])
        ports.setEditable(True)
        baud = combo(['9600','57600','115200','230400'],2)
        fields.addRow('Port',ports)
        fields.addRow('Baud',baud)
        controls = QDialogButtonBox(QDialogButtonBox.Ok|QDialogButtonBox.Cancel)
        controls.accepted.connect(dialog.accept)
        controls.rejected.connect(dialog.reject)
        fields.addRow(controls)
        if not dialog.exec() or not ports.currentText().strip():
            return
        if not self.allow_replace():
            return
        device = QSerialPort(self)
        device.setPortName(ports.currentText().strip())
        device.setBaudRate(int(baud.currentText()))
        if not device.open(QIODevice.ReadOnly):
            QMessageBox.warning(self,'Serial',device.errorString())
            device.deleteLater()
            return
        self.load([], 'SERIAL')
        self.port = device
        self.live.setText('Disconnect')
        self.serial_buffer = bytearray()
        self.bad_lines = 0
        self.set_transport(False)
        device.readyRead.connect(self.receive)
        device.errorOccurred.connect(self.serial_error)
        self.log_event('Listening on '+device.portName())
        self.statusBar().showMessage('Receive only   ·   Save CSV exports the current buffer before changing sources.')

    def serial_error(self, error):
        if self.port and error in (QSerialPort.ResourceError,QSerialPort.ReadError):
            self.log_event(self.port.errorString())
            self.end_serial()

    def end_serial(self):
        if self.port:
            device,self.port=self.port,None
            device.close()
            device.deleteLater()
            self.live.setText('Serial')
            self.set_transport(True)
            self.source.setText('BUFFER')
            self.log_event('Serial closed')
            self.statusBar().showMessage('Disconnected   ·   Save CSV to retain this buffer.')

    def receive(self):
        if not self.port:
            return
        self.serial_buffer.extend(bytes(self.port.readAll()))
        while b'\n' in self.serial_buffer:
            line,_,self.serial_buffer = self.serial_buffer.partition(b'\n')
            try:
                obj = json.loads(line)
                if not isinstance(obj,dict) or not any(k in obj for k in ('roll','pitch','alt_m','alt_rel_m','lat','spd_mps')):
                    raise ValueError()
                packet = decode(obj,time.time())
            except (ValueError,TypeError,OverflowError):
                self.bad_lines += 1
                continue
            if self.rows:
                gap = packet.ts-self.rows[-1].ts
                if gap>.001 and not math.isfinite(packet.rate_hz):
                    packet.rate_hz = 1/gap
            self.rows.append(packet)
            self.unsaved = True
            self.display.append(self.raw_filter.apply(packet,self.level.currentText()))
            self.times.append(packet.ts-self.rows[0].ts)
            self.dirty = True
        if len(self.serial_buffer)>65536:
            self.serial_buffer.clear()
            self.bad_lines += 1

    def set_transport(self, enable):
        for control in (self.slider,self.play,self.restart,self.speed):
            control.setEnabled(enable)

    def load(self,rows,title,sim=None):
        self.end_serial()
        self.pause()
        self.earth.clear()
        self.source.setText(title)
        self.rows,self.sim = rows,sim
        self.unsaved = False
        self.times = [r.ts-rows[0].ts for r in rows]
        self.index = 0
        self.dirty = False
        self.slider.blockSignals(True)
        self.slider.setRange(0,max(0,len(rows)-1))
        self.slider.blockSignals(False)
        self.log.clear()
        self.events.clear()
        self.refilter()
        self.log_event('Loaded  ·  '+title.lower())
        if sim and sim.staged:
            for stamp in (0,self.times[1],4,12,24):
                self.events.append(bisect.bisect_left(self.times,stamp))
                self.log.addItem(f'T+ {stamp:07.2f}    Demo cue   /   {sim.phase_label(stamp)}')
        elif sim:
            self.log_event(f"Demo seed {self.config['seed']}   /   {len(sim.bursts)} gusts   /   history {self.history} s")

    def refilter(self):
        self.raw_filter = DisplayFilter()
        self.last_sim_fit = None
        self.display = [self.raw_filter.apply(p,self.level.currentText()) for p in self.rows]
        self.draw()

    def log_event(self, text):
        t = self.times[self.index] if self.times else 0
        self.log.addItem(f'T+ {t:07.2f}    {text}')
        self.events.append(self.index)
        self.log.scrollToBottom()

    def bookmark(self):
        self.log_event('Bookmark')

    def jump_event(self, item):
        if not self.port:
            i = self.events[self.log.row(item)]
            self.pause()
            self.seek(i)

    def pause(self):
        self.playing = False
        self.play.setText('▶   Play')

    def reanchor(self):
        self.anchor = time.monotonic()
        self.start = self.times[self.index] if self.times else 0

    def rewind(self):
        self.pause()
        self.seek(0)

    def toggle(self):
        if self.port or not self.rows:
            return
        if self.playing:
            self.pause()
        else:
            if self.index==len(self.rows)-1:
                self.seek(0)
            self.reanchor()
            self.playing = True
            self.play.setText('Ⅱ   Pause')

    def slider_change(self, index):
        if not self.port and index!=self.index:
            self.pause()
            self.seek(index)

    def seek(self, index):
        if self.rows:
            self.index = max(0,min(index,len(self.rows)-1))
            self.draw()

    @Slot()
    def tick(self):
        if self.port:
            if self.dirty:
                self.dirty = False
                self.slider.setMaximum(len(self.rows)-1)
                self.seek(len(self.rows)-1)
                self.statusBar().showMessage(f'Receiving   /   {self.bad_lines} ignored lines   ·   Save CSV before switching sources')
            return
        if self.playing:
            position = self.start + (time.monotonic()-self.anchor)*float(self.speed.currentText()[:-1])
            i = min(len(self.rows)-1,bisect.bisect_right(self.times,position)-1)
            if i!=self.index:
                self.seek(i)
            if i==len(self.rows)-1:
                self.pause()
                self.log_event('End of run')

    def draw(self):
        i = self.index
        now = self.times[i] if self.times else 0
        self.slider.blockSignals(True)
        self.slider.setValue(i)
        self.slider.blockSignals(False)
        self.clock.setText(f'T+ {int(now//60):02}:{now%60:05.2f}')
        self.total.setText(f'{self.times[-1] if self.times else 0:.1f} s')
        self.body.angles = None
        self.guide.setText('Recorded coordinates   ·   Ground projection only')
        self.coords.setText('Waiting for coordinates')
        self.angles.setText('—')
        for item in self.stats:
            item.setText('—')
        if self.display:
            row = self.display[i]
            self.stats[0].setText(pretty(row.alt_m)+' m')
            self.stats[1].setText(pretty(row.spd_mps)+' m/s')
            self.stats[2].setText(pretty(row.rssi_dbm,0)+' dBm')
            self.stats[3].setText(pretty(row.rate_hz)+' Hz')
            self.stats[4].setText(f'{i+1:,}')
            self.body.angles = row.roll,row.pitch,row.yaw
            self.angles.setText('    '.join(f'{name} {pretty(v)}°' for name,v in
                                      zip(('R','P','Y'),self.body.angles)))
        staged = self.sim is not None and self.sim.staged
        self.body.demo_time = now if staged else None
        self.body.phase = self.sim.phase_label(now) if staged else ''
        self.body.update()
        self.preview_bar.setVisible(staged)
        seconds = self.preview_range.value()/10
        yellow,pink = demo_overlay(self.sim,i,self.order,self.history,scene_seconds=seconds)
        # Smooth the visual overlay only during normal demo playback, never on seeks.
        tau = DisplayFilter.levels[self.level.currentText()]
        if pink and not self.sim.staged and self.playing and tau and self.last_sim_fit:
            stamp, old = self.last_sim_fit
            if 0 < now - stamp < .5:
                weight = -math.expm1(-(now-stamp)/tau)
                pink = [(*b[:3],a[3]+(b[3]-a[3])*weight) for a,b in zip(old,pink)]
        self.last_sim_fit = (now,pink) if pink else None
        if self.sim and self.sim.staged:
            self.source.setText('DEMO   /   '+self.sim.phase_label(now))
            self.preview_readout.setText('Off' if not seconds else 'Full' if seconds==24 else f'{seconds:.1f} s')
            status = ('Off' if not seconds else 'Landed' if not pink else
                      'To ground' if pink[-1][0] == self.sim.duration else f'{seconds:.1f} s')
            self.guide.setText(f'<font color="{CYAN}">● Trail</font>　'
                               f'<font color="{GOLD}">– – Scripted reference · ≤20 s</font>　'
                               f'<font color="{PINK}">━━ Scripted preview · {status}</font>')
        elif self.sim:
            self.guide.setText(f'<font color="{CYAN}">●  Demo trail</font>　 <font color="{GOLD}">– –  Reference · ≤20 s</font>'
                               + (f'　 <font color="{PINK}">━━  Altitude fit · ≤3 s</font>' if self.order else ''))
        left = max(0,i-1499,bisect.bisect_left(self.times,now-90))
        limits = (0,24) if self.sim else (max(0,now-90),max(10,now))
        for trace in self.traces:
            trace.refresh(self.display[left:i+1],self.times[left:i+1],limits,yellow,pink)
        xyz = [(p.lon,p.lat,p.alt_m if math.isfinite(p.alt_m) else 0.)
               for p in self.display[max(0,i-2999):i+1] if abs(p.lon)<=180 and abs(p.lat)<=90]
        if xyz:
            x,y,_ = xyz[-1]
            self.coords.setText(f'LAT   {y:.6f}°       LON   {x:.6f}°')
            self.track.setAspectLocked(True, ratio=max(.01,math.cos(math.radians(y))))
            self.line.setData([p[0] for p in xyz],[p[1] for p in xyz])
            self.dot.setData([x],[y])
        else:
            self.line.clear()
            self.dot.clear()
        with self.earth.lock:
            self.earth.points.clear()
            self.earth.points.extend(xyz)
            self.earth.simulated = self.sim is not None
            self.earth.future = [p[1:4] for p in yellow]
            self.earth.pink = [p[1:4] for p in pink]

    def closeEvent(self,event):
        if not self.allow_replace():
            event.ignore()
            return
        self.timer.stop()
        if getattr(self, 'previous_docks', None) is not None:
            self.toggle_focus()
        self.end_serial()
        self.settings.setValue('layout',self.saveState())
        self.settings.setValue('geometry',self.saveGeometry())
        self.settings.setValue('level',self.level.currentText())
        self.settings.setValue('sceneTenths',self.preview_range.value())
        self.settings.setValue('channels',[t.combo.currentData() for t in self.traces])
        if self.web:
            self.web.stop()
        self.earth.close()
        super().closeEvent(event)


def application():
    app = QApplication.instance() or QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setStyleSheet(STYLE)
    pg.setConfigOptions(antialias=True,foreground='#93abc2')
    return app


if __name__ == '__main__':
    app = application()
    console = Console(offline='--offline' in sys.argv)
    console.showMaximized() if not console.settings.contains('geometry') else console.show()
    sys.exit(app.exec())

