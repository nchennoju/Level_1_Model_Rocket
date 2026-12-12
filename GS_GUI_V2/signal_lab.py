"""Self-contained periodic signal experiment. No telemetry or file inputs."""
import csv
from dataclasses import dataclass
from time import perf_counter

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QComboBox, QDialog, QDoubleSpinBox,
                               QHBoxLayout, QLabel, QPushButton, QSpinBox, QVBoxLayout,
                               QWidget, QTabWidget, QTableWidget, QTableWidgetItem,
                               QHeaderView, QSizePolicy, QAbstractItemView, QFileDialog, QMessageBox)

HZ = 10
PERIOD = 60
CALIBRATION = 200
TRIALS = 500
TOTAL = 1 + CALIBRATION + TRIALS
METHODS = ('Raw', 'Moving average', 'Exponential')
COLORS = ('#b9c8dc', '#55dfcc', '#ff90ce')


@dataclass
class Experiment:
    past: np.ndarray
    future: np.ndarray
    truth: np.ndarray
    inputs: np.ndarray
    fitted: np.ndarray
    forecasts: np.ndarray
    errors: np.ndarray
    rmse: np.ndarray
    mean_rmse: np.ndarray
    low: np.ndarray
    high: np.ndarray
    inner_low: np.ndarray
    inner_high: np.ndarray
    metrics: np.ndarray
    lead_rmse: np.ndarray
    widths: np.ndarray

COLUMNS = ('Mean RMSE', 'MAE', 'Peak |error|', 'Lag (s)', 'Batch (ms)', '50% cover', '90% cover')


def score(errors):
    """Split the displayed sample, calibration draws and evaluation draws."""
    calibrate = np.abs(errors[:, 1:1+CALIBRATION])
    test = errors[:, 1+CALIBRATION:]
    radii = np.quantile(calibrate, [.5,.9], axis=1, method='higher')
    magnitude = np.abs(test)
    coverage = np.stack([(magnitude <= radius[:,None,:]).mean(axis=(1,2))
                         for radius in radii], axis=1)
    return radii, test, coverage


def export_scores(path, result, settings):
    with open(path, 'w', newline='', encoding='utf8') as stream:
        writer = csv.writer(stream)
        writer.writerow(['method', *settings, 'calibration_trials', 'test_trials',
                         *COLUMNS, 'lead_seconds', 'lead_rmse', 'radius_50', 'radius_90'])
        for i, name in enumerate(METHODS):
            for j, lead in enumerate(result.future):
                writer.writerow([name, *settings.values(), CALIBRATION, TRIALS,
                                 *result.metrics[i], lead, result.lead_rmse[i,j],
                                 *result.widths[:,i,j]])


def experiment(seed=42, noise=.55, span=3, cycles=3, horizon=10):
    """Fit a six-second repeating pattern, independently for each noisy trial."""
    if not (1 <= span <= 20 and 1 <= horizon <= 20 and 1 <= cycles <= 10):
        raise ValueError('Settings outside the signal lab range')
    n = cycles * PERIOD
    # A fixed warm-up makes changes in filter span independent of the noise draw.
    warm = 2 * PERIOD
    ticks = np.arange(-n-warm+1, 1)
    ahead = np.arange(1, horizon*HZ+1)
    phase = 2*np.pi*np.arange(PERIOD)/PERIOD
    wave = np.sin(phase + .35) + .26*np.cos(2*phase - .5)
    rng = np.random.default_rng(seed)
    # Generate the maximum history in every case to align the recent observations.
    draws = rng.standard_normal((TOTAL, 10*PERIOD+warm))
    raw = wave[ticks % PERIOD] + noise * draws[:, -len(ticks):]
    # Causal filters see only the history, including warm-up. Compare the same
    # span for both methods. Exponential weights use the conventional EMA span.
    def moving():
        windows = np.lib.stride_tricks.sliding_window_view(raw, span, axis=1)
        return windows[:, -n:].mean(axis=-1)

    def exponential():
        result = raw.copy()
        alpha = 2. / (span+1)
        for i in range(1, raw.shape[1]):
            result[:, i] = alpha*raw[:, i] + (1-alpha)*result[:, i-1]
        return result[:, -n:]

    histories, fits, forecasts, cost = [], [], [], []
    for transform in (lambda: raw[:, -n:], moving, exponential):
        start = perf_counter()
        values = transform()
        pattern = values.reshape(TOTAL, cycles, PERIOD).mean(axis=1)
        forecasts.append(pattern[:, (ahead-1) % PERIOD])
        cost.append((perf_counter()-start)*1000)
        histories.append(values[0].copy())
        fits.append(np.tile(pattern[0], cycles))
    truth = wave[ahead % PERIOD]
    forecast = np.stack(forecasts)
    errors = forecast - truth
    widths, test, coverage = score(errors)
    mean_rmse = np.sqrt(np.mean(test**2, axis=2)).mean(axis=1)
    lead_rmse = np.sqrt(np.mean(test**2,axis=1))
    # Delay of the six-second fundamental from the causal filter response.
    omega = 2*np.pi/PERIOD
    alpha = 2./(span+1)
    response = [1, np.exp(-1j*omega*np.arange(span)).mean(),
                alpha/(1-(1-alpha)*np.exp(-1j*omega))]
    delay = np.abs(np.angle(response))/(omega*HZ)
    metrics = np.column_stack((mean_rmse, np.abs(test).mean(axis=(1,2)),
                               np.abs(test).max(axis=(1,2)),delay,cost,coverage*100))
    shown = forecast[:, 0]
    return Experiment(ticks[-n:]/HZ, ahead/HZ, truth, np.stack(histories),
                      np.stack(fits), shown, errors[:,0],
                      np.sqrt(np.mean(errors[:,0]**2, axis=1)), mean_rmse,
                      shown-widths[1], shown+widths[1], shown-widths[0], shown+widths[0],
                      metrics, lead_rmse, widths)


class SignalLab(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Synthetic signal laboratory')
        self.resize(1080, 730)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(18,14,18,14)
        outer.setSpacing(10)
        heading = QLabel('SYNTHETIC LAB     /     INPUT SMOOTHING')
        heading.setObjectName('brand')
        outer.addWidget(heading)
        periodic = QWidget()
        outer.addWidget(periodic)
        settings = QVBoxLayout(periodic)
        settings.setContentsMargins(0,0,0,0)
        settings.addWidget(QLabel('Six-second repeating signal in arbitrary units. '
                               'The fit uses only samples at or before 0 s. No flight data is used.'))
        controls = QHBoxLayout()
        settings.addLayout(controls)
        self.method = QComboBox()
        self.method.addItems(METHODS)
        self.method.setCurrentIndex(1)
        def number(low, high, value, unit=''):
            widget = QSpinBox()
            widget.setRange(low, high)
            widget.setValue(value)
            widget.setSuffix(unit)
            return widget
        self.span = number(1,20,3)
        self.cycles = number(1,10,3)
        self.horizon = number(1,20,10,' s')
        self.noise = QDoubleSpinBox()
        self.noise.setRange(0,3)
        self.noise.setSingleStep(.05)
        self.noise.setValue(.55)
        self.seed = number(0,999999,42)
        self.span.setToolTip('Filter span in samples at 10 Hz. A span of 1 disables smoothing.')
        self.cycles.setToolTip('Each observed cycle adds six seconds of fit history.')
        self.noise.setToolTip('Standard deviation of independent Gaussian noise.')
        for name, control in [('Fitter input', self.method), ('Span at 10 Hz', self.span),
                              ('Past cycles', self.cycles), ('Noise σ', self.noise),
                              ('Forecast', self.horizon), ('Seed', self.seed)]:
            group = QVBoxLayout()
            group.addWidget(QLabel(name))
            group.addWidget(control)
            controls.addLayout(group)
        again = QPushButton('Next seed')
        again.clicked.connect(lambda: self.seed.setValue((self.seed.value()+1)%1000000))
        controls.addWidget(again,0,Qt.AlignBottom)
        self.tabs = QTabWidget()
        outer.addWidget(self.tabs,1)
        page = QWidget()
        self.tabs.addTab(page,'Forecast && uncertainty')
        outer = QVBoxLayout(page)
        self.plot = pg.PlotWidget(background='#101d2c')
        self.residuals = pg.PlotWidget(background='#101d2c')
        for graph in (self.plot,self.residuals):
            graph.showGrid(x=True,y=True,alpha=.2)
            graph.setMenuEnabled(False)
            graph.hideButtons()
            graph.setMouseEnabled(x=False,y=False)
            graph.addItem(pg.InfiniteLine(pos=0,angle=90,pen=pg.mkPen('#819ab4',style=Qt.DashLine)))
        self.plot.setLabel('left','Signal')
        self.residuals.setLabel('left','Error')
        self.residuals.setLabel('bottom','Seconds ahead',units='s')
        self.residuals.setTitle("Forecast error by lead time", size="10pt", color="#9bb1ca")
        outer.addWidget(self.plot,3)
        outer.addWidget(self.residuals,2)
        self.plot.addLegend(offset=(8,6),colCount=3,labelTextColor='#deebf5',brush=pg.mkBrush(10,21,34,230))
        self.band = pg.PlotCurveItem(pen=None,fillLevel='enclosed',brush=pg.mkBrush(255,110,195,60))
        self.inner = pg.PlotCurveItem(pen=None,fillLevel='enclosed',brush=pg.mkBrush(255,110,195,102))
        self.plot.addItem(self.band)
        self.plot.addItem(self.inner)
        self.raw = self.plot.plot(name='Observed',pen=None,symbol='o',symbolSize=4,
                                  symbolBrush='#7894b0',symbolPen=None)
        self.filtered = self.plot.plot(name='Fitter input',pen=pg.mkPen('#55dfcc',width=1.6))
        self.fit = self.plot.plot(name='Past fit',pen=pg.mkPen('#ebf3fe',style=Qt.DashLine))
        self.truth = self.plot.plot(name='Known future',pen=pg.mkPen('#9af7ab',width=2))
        self.ahead = self.plot.plot(name='Forecast',pen=pg.mkPen('#ff78c8',width=2.5))
        self.residuals.addItem(pg.InfiniteLine(pos=0,angle=0,pen='#60758c'))
        self.curves = [self.residuals.plot(pen=pg.mkPen(c,width=1.5)) for c in COLORS]
        self.scores = []
        scores = QHBoxLayout()
        for name,color in zip(METHODS,COLORS):
            card = QLabel()
            card.setStyleSheet(f'background:#142539; color:{color}; padding:9px; border-radius:5px')
            scores.addWidget(card,1)
            self.scores.append(card)
        outer.addLayout(scores)
        self.note = QLabel()
        self.note.setWordWrap(True)
        outer.addWidget(self.note)
        help_text = QLabel('Pink shows the forecast. Inner and outer bands target 50% and 90% pointwise coverage. '
                           'Green shows the known future. See Benchmarks for measured coverage.')
        help_text.setWordWrap(True)
        help_text.setObjectName('muted')
        outer.addWidget(help_text)
        bench = QWidget()
        self.tabs.addTab(bench, 'Benchmarks')
        layout = QVBoxLayout(bench)
        row = QHBoxLayout()
        self.summary = QLabel()
        row.addWidget(self.summary,1)
        save = QPushButton('Export CSV…')
        save.clicked.connect(self.export)
        row.addWidget(save)
        layout.addLayout(row)
        self.grid = QTableWidget(len(METHODS),len(COLUMNS))
        self.grid.setHorizontalHeaderLabels(COLUMNS)
        self.grid.setVerticalHeaderLabels(METHODS)
        self.grid.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.grid.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.grid.setSelectionMode(QAbstractItemView.NoSelection)
        self.grid.setStyleSheet('QHeaderView::section{background:#203349;color:#dfecff;border:0;padding:6px;}')
        self.grid.setFixedHeight(135)
        layout.addWidget(self.grid)
        self.leads = pg.PlotWidget(background='#101d2c')
        for chart in (self.plot,self.residuals,self.leads):
            chart.setMinimumSize(220,98)
            chart.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Ignored)
        self.leads.getAxis('left').enableAutoSIPrefix(False)
        self.leads.setLabel('left','RMSE')
        self.leads.setLabel('bottom','Seconds ahead',units='s')
        self.leads.showGrid(x=True,y=True,alpha=.22)
        self.leads.addLegend(colCount=3, labelTextColor='#deebf5', brush=pg.mkBrush(10,21,34,220))
        self.by_method = [self.leads.plot(name=name,pen=pg.mkPen(color,width=2))
                          for name,color in zip(METHODS,COLORS)]
        layout.addWidget(self.leads,1)
        explanation = QLabel('200 independent noise trials set the two band widths at each lead time. '
                             'Coverage is the percentage of points inside each band across 500 separate trials. '
                             'Lag is the delay of the six-second component. Batch time covers filtering and fitting '
                             '701 signals on this machine and varies between runs.')
        explanation.setWordWrap(True)
        layout.addWidget(explanation)
        for control in (self.span,self.cycles,self.horizon,self.noise,self.seed):
            control.valueChanged.connect(self.refresh)
        from state_lab import StateLab
        self.state_lab = StateLab()
        self.tabs.addTab(self.state_lab,'State estimation')
        def change_page(_):
            active = self.tabs.currentWidget() is self.state_lab
            periodic.setVisible(not active)
            heading.setText('SYNTHETIC LAB     /     ' + ('STATE ESTIMATION' if active else 'INPUT SMOOTHING'))
        self.tabs.currentChanged.connect(change_page)
        self.method.currentIndexChanged.connect(self.display_result)
        self.refresh()

    def export(self):
        path,_ = QFileDialog.getSaveFileName(self,'Export benchmark','signal_benchmark.csv','CSV (*.csv)')
        if path:
            try:
                export_scores(path, self.result, self.settings)
            except OSError as error:
                QMessageBox.warning(self,'Export failed',str(error))

    def refresh(self):
        self.settings = dict(seed=self.seed.value(), noise=self.noise.value(),
                             span=self.span.value(), cycles=self.cycles.value(),
                             horizon=self.horizon.value())
        self.result = result = experiment(**self.settings)
        self.summary.setText(f'{TRIALS} matched test trials    /    {self.horizon.value()} s forecast    /    '
                             f'Noise σ {self.noise.value():.2f}    /    Seed {self.seed.value()}')
        for i, values in enumerate(result.metrics):
            for j,value in enumerate(values):
                item = QTableWidgetItem(f'{value:.1f}%' if j>=5 else f'{value:.3f}')
                item.setTextAlignment(Qt.AlignCenter)
                item.setForeground(pg.mkColor(COLORS[i]))
                self.grid.setItem(i,j,item)
            self.by_method[i].setData(result.future,result.lead_rmse[i])
        self.leads.setXRange(0,result.future[-1],padding=.01)
        self.display_result()

    def display_result(self):
        result = self.result
        selected = self.method.currentIndex()
        self.raw.setData(result.past,result.inputs[0])
        self.filtered.setData(result.past,result.inputs[selected])
        self.fit.setData(result.past,result.fitted[selected])
        self.truth.setData(result.future,result.truth)
        self.ahead.setData(result.future,result.forecasts[selected])
        edges = np.r_[result.future,result.future[::-1]]
        self.band.setData(edges,np.r_[result.low[selected],result.high[selected,::-1]])
        self.inner.setData(edges,np.r_[result.inner_low[selected],result.inner_high[selected,::-1]])
        self.plot.setXRange(result.past[0],result.future[-1],padding=.015)
        self.residuals.setXRange(0,result.future[-1],padding=.005)
        for i,method in enumerate(METHODS):
            self.curves[i].setData(result.future,result.errors[i])
            self.scores[i].setText(f'<b>{method}</b>  ·  RMSE {result.rmse[i]:.3f}'
                                   f'<br>{TRIALS}-trial mean   {result.mean_rmse[i]:.3f}')
        delta = result.mean_rmse[selected] - result.mean_rmse[0]
        if selected==0:
            text = 'Raw baseline selected. Choose a filter to see how it changes the fitted pattern.'
        elif abs(delta)<.0005:
            text = 'No measurable difference from raw input at the displayed precision.'
        else:
            change = 'lower' if delta<0 else 'higher'
            text = f'{METHODS[selected]} produced {abs(delta):.3f} {change} mean forecast RMSE than raw input.'
        self.note.setText(text)
