"""Scalar level estimation on built-in, dimensionless signals. No external inputs."""
from dataclasses import dataclass

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox,
                               QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox, QSizePolicy)

SIGNALS = ('Random walk', 'Sine wave', 'Damped oscillation', 'Spring oscillation',
           'Pendulum angle', 'Changing frequency', 'Abrupt steps')
RATE = 10
PAST = 181
TRIALS = 200
WALK_SIGMA = .12
TEAL, GOLD, GREEN, PINK = '#5ee7d2', '#ffc76a', '#9cf5a9', '#ff8acc'


@dataclass
class Result:
    time: np.ndarray
    truth: np.ndarray
    observed: np.ndarray
    kalman: np.ndarray
    ema: np.ndarray
    radius: np.ndarray
    gain: np.ndarray
    errors: np.ndarray
    coverage: np.ndarray


def _signals(name, rng):
    """A fixed-length draw keeps the history unchanged when moving the horizon."""
    n = PAST + 20*RATE
    shape = (TRIALS+1,n)
    t = np.arange(n)/RATE
    if name == 'Random walk':
        steps = rng.normal(0,WALK_SIGMA,shape)
        steps[:,0] = rng.normal(0,1,len(steps))
        return steps.cumsum(axis=1)
    phase = rng.uniform(-np.pi,np.pi,(shape[0],1))
    if name == 'Sine wave':
        return np.sin(t + phase)
    if name == 'Damped oscillation':
        return 2*np.exp(-t/12)*np.cos(t*1.6 + phase)
    if name == 'Spring oscillation':
        return np.cos(2.8*t+phase) + .35*np.cos(1.2*t+phase)
    if name == 'Changing frequency':
        return np.sin(.35*t+.065*t*t+phase)
    if name == 'Abrupt steps':
        return rng.uniform(-2,2,(shape[0],10))[:, np.arange(n)//40]
    if name == 'Pendulum angle':
        # Synthetic nonlinear oscillation, normalized time and angle in radians.
        angle = np.empty(shape)
        angle[:,0] = rng.uniform(.6,2.2,shape[0])
        rate = np.zeros(shape[0])
        for i in range(1,n):
            rate -= np.sin(angle[:,i-1])/RATE
            angle[:,i] = angle[:,i-1] + rate/RATE
        return angle
    raise ValueError('Unknown synthetic experiment')


def run_lab(name='Random walk', seed=42, noise=.5, drift=WALK_SIGMA,
            alpha=.2, loss=0, gap=False, horizon=6):
    """Run one illustrated example and an independent set of 200 matched trials."""
    if not (1 <= horizon <= 20 and 0 <= loss <= 100 and 0 < alpha <= 1
            and noise >= 0 and drift >= 0):
        raise ValueError('Invalid lab parameters')
    signal_rng, obs_rng, drop_rng = [np.random.default_rng(s) for s in
                                    np.random.SeedSequence(seed).spawn(3)]
    n = PAST + horizon*RATE
    ticks = (np.arange(n)-PAST+1)/RATE
    truth = _signals(name,signal_rng)[:,:n]
    history = truth[:,:PAST]
    observed = history + obs_rng.normal(0,noise,history.shape)
    missing = drop_rng.random(history.shape) < loss/100
    if gap:
        missing[:,(ticks[:PAST]>=-9) & (ticks[:PAST]<-6)] = True
    observed[missing] = np.nan

    # Scalar random-walk prior. Only the history contains measurements.
    means = np.zeros_like(truth)
    ema = np.zeros_like(truth)
    variance = np.ones_like(truth)
    gain = np.zeros_like(truth)
    seen = np.zeros(len(truth),dtype=bool)
    for k in range(n):
        if k:
            means[:,k] = means[:,k-1]
            ema[:,k] = ema[:,k-1]
            variance[:,k] = variance[:,k-1] + drift**2
        if k >= PAST:
            continue
        valid = ~missing[:,k]
        prior = variance[valid,k]
        weight = prior/(prior+noise**2) if noise else np.ones_like(prior)
        gain[valid,k] = weight
        if noise:
            means[valid,k] += weight*(observed[valid,k]-means[valid,k])
        else:
            means[valid,k] = observed[valid,k]
        variance[valid,k] = (1-weight)*prior
        ema[valid,k] += np.where(seen[valid],alpha,1.)*(observed[valid,k]-ema[valid,k])
        seen |= valid

    # The first run drives the picture. Scores exclude it, and include missed samples.
    radius = 1.6448536269514722*np.sqrt(variance)
    errors = []
    coverage = []
    for section in (slice(0,PAST),slice(PAST,None)):
        residual = means[1:,section]-truth[1:,section]
        errors.append([np.sqrt(np.mean(residual**2)),
                       np.sqrt(np.mean((ema[1:,section]-truth[1:,section])**2))])
        coverage.append(100*np.mean(np.abs(residual)<=radius[1:,section]))
    return Result(ticks,truth[0],observed[0],means[0],ema[0],radius[0],
                  gain[0],np.array(errors),np.array(coverage))


class StateLab(QWidget):
    def __init__(self):
        super().__init__()
        outer = QVBoxLayout(self)
        controls = QHBoxLayout()
        outer.addLayout(controls)
        self.signal = QComboBox()
        self.signal.addItems(SIGNALS)

        def number(lo,hi,value,step=1):
            field = QSpinBox() if step==1 else QDoubleSpinBox()
            field.setRange(lo,hi)
            field.setSingleStep(step)
            field.setValue(value)
            field.setKeyboardTracking(False)
            return field

        self.noise = number(0,3,.5,.05)
        self.drift = number(0,1,WALK_SIGMA,.01)
        self.alpha = number(.01,1,.2,.05)
        self.loss = number(0,100,0)
        self.horizon = number(1,20,6)
        self.seed = number(0,999999,42)
        self.drift.setToolTip('Assumed standard deviation of a level change per sample. Changes the estimator only.')
        self.alpha.setToolTip('Weight on the newest observation in the exponential moving average.')
        self.noise.setToolTip('Gaussian observation noise standard deviation, also known to the estimator.')
        for title, field in [('Synthetic signal',self.signal),('Noise σ',self.noise),
                             ('Drift σ',self.drift),('EMA α',self.alpha),
                             ('Loss %',self.loss),('Future (s)',self.horizon),('Seed',self.seed)]:
            column = QVBoxLayout()
            column.addWidget(QLabel(title))
            column.addWidget(field)
            controls.addLayout(column)
        row = QHBoxLayout()
        self.gap = QCheckBox('3 s observation gap')
        row.addWidget(self.gap)
        self.status = QLabel()
        row.addWidget(self.status)
        row.addStretch()
        next_seed = QPushButton('Next seed')
        next_seed.clicked.connect(lambda: self.seed.setValue((self.seed.value()+1)%1000000))
        row.addWidget(next_seed)
        outer.addLayout(row)

        self.gap_regions = []
        self.plot = pg.PlotWidget(background='#101d2c')
        self.error_plot = pg.PlotWidget(background='#101d2c')
        for chart, caption, stretch in ((self.plot,'Level',3),(self.error_plot,'Error',2)):
            chart.setMinimumSize(250,95)
            chart.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Ignored)
            chart.showGrid(x=True,y=True,alpha=.22)
            chart.setLabel('left',caption)
            chart.setMouseEnabled(x=False,y=False)
            chart.setMenuEnabled(False)
            chart.hideButtons()
            chart.addItem(pg.InfiniteLine(0,angle=90,pen=pg.mkPen('#9db1c8',style=Qt.DashLine)))
            region = pg.LinearRegionItem((-9,-6),movable=False,pen=pg.mkPen('#957c54'),
                                         brush=pg.mkBrush(246,177,78,32))
            region.setZValue(-2)
            chart.addItem(region,ignoreBounds=True)
            self.gap_regions.append(region)
            outer.addWidget(chart,stretch)
        self.error_plot.setXLink(self.plot)
        self.error_plot.setLabel('bottom','Time relative to end of observations',units='s')
        self.plot.addLegend(offset=(6,4),colCount=5,labelTextColor='#edf4ff',brush=pg.mkBrush(10,21,34,215))
        self.band = pg.PlotCurveItem(pen=None,fillLevel='enclosed',brush=pg.mkBrush(90,225,205,43))
        self.plot.addItem(self.band)
        self.obs = self.plot.plot(name='Observed',pen=None,symbol='o',symbolSize=4,
                                  symbolPen=None,symbolBrush='#98a6c1')
        self.truth = self.plot.plot(name='Truth',pen=pg.mkPen(GREEN,width=1.6))
        self.smooth = self.plot.plot(name='EMA',pen=pg.mkPen(GOLD,width=1.6))
        self.estimate = self.plot.plot(name='Kalman',pen=pg.mkPen(TEAL,width=2.2))
        self.forecast = self.plot.plot(name='Hold forecast',pen=pg.mkPen(PINK,width=2.4,style=Qt.DashLine))
        self.error_plot.addItem(pg.InfiniteLine(0,angle=0,pen='#687c95'))
        self.ema_error = self.error_plot.plot(pen=pg.mkPen(GOLD,width=1.4))
        self.k_error = self.error_plot.plot(pen=pg.mkPen(TEAL,width=1.6))
        self.cards = []
        row = QHBoxLayout()
        for _ in range(3):
            text = QLabel()
            text.setStyleSheet('background:#13283d;padding:8px;border-radius:6px')
            self.cards.append(text)
            row.addWidget(text,1)
        outer.addLayout(row)
        self.info = QLabel()
        self.info.setWordWrap(True)
        outer.addWidget(self.info)
        for widget in [self.noise,self.drift,self.alpha,self.loss,self.seed,self.horizon]:
            widget.valueChanged.connect(self.refresh)
        self.gap.toggled.connect(self.refresh)
        self.signal.currentIndexChanged.connect(self.refresh)
        self.refresh()

    def refresh(self):
        r = run_lab(self.signal.currentText(), self.seed.value(), self.noise.value(),
                    self.drift.value(),self.alpha.value(),self.loss.value(),
                    self.gap.isChecked(),self.horizon.value())
        for region in self.gap_regions:
            region.setVisible(self.gap.isChecked())
        t = r.time
        valid = np.isfinite(r.observed)
        self.obs.setData(t[:PAST][valid],r.observed[valid])
        self.truth.setData(t,r.truth)
        self.estimate.setData(t[:PAST],r.kalman[:PAST])
        self.smooth.setData(t[:PAST],r.ema[:PAST])
        self.forecast.setData(t[PAST-1:],r.kalman[PAST-1:])
        self.band.setData(np.r_[t,t[::-1]],np.r_[r.kalman-r.radius,(r.kalman+r.radius)[::-1]])
        self.k_error.setData(t,r.kalman-r.truth)
        self.ema_error.setData(t,r.ema-r.truth)
        self.plot.setXRange(t[0],t[-1],padding=.01)
        self.status.setText(f'{valid.sum()} / {PAST} observed   ·   Final Kalman gain {r.gain[PAST-1]:.2f}')
        for i,heading in enumerate(('Estimation RMSE','Future RMSE')):
            self.cards[i].setText(f'<b>{heading}</b><br><font color="{TEAL}">Kalman {r.errors[i,0]:.3f}</font>'
                                  f'　<font color="{GOLD}">EMA {r.errors[i,1]:.3f}</font>')
        self.cards[2].setText(f'<b>90% band coverage</b><br>Past {r.coverage[0]:.1f}%　Future {r.coverage[1]:.1f}%')
        self.info.setText('One synthetic example above. Scores use 200 other trials. The scalar filter assumes a random walk. '
                          'After 0 s both methods hold their final level. Shading shows model uncertainty, which can be misleading on other signals.')
