"""Replay two simulation series against the same elapsed clock."""

from time import monotonic
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QTimer, Qt
from PySide6.QtWidgets import (
    QWidget,
    QComboBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
)


class Playback(QWidget):
    def __init__(self, chart):
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.button = QPushButton("Play")
        self.button.setMinimumWidth(80)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.speed = QComboBox()
        self.speed.addItems(["1×", "2×", "5×", "10×"])
        self.clock = QLabel()
        self.clock.setMinimumWidth(365)
        self.clock.setStyleSheet("font:10pt Consolas")
        for w in (self.button, self.speed, self.slider, self.clock):
            layout.addWidget(w, 1 if w is self.slider else 0)
        self.cursor = pg.InfiniteLine(angle=90, pen=pg.mkPen("#5fe7d0", width=1))
        chart.addItem(self.cursor, ignoreBounds=True)
        self.timer = QTimer(self)
        self.timer.setInterval(40)
        self.timer.timeout.connect(self.tick)
        self.slider.sliderPressed.connect(self.pause)
        self.slider.valueChanged.connect(self.read)
        self.button.clicked.connect(self.toggle)
        self.reset()

    def reset(self, pair=None):
        self.pause()
        self.pair = pair
        self.setEnabled(pair is not None)
        self.cursor.setVisible(pair is not None)
        self.slider.setMaximum(
            round(1000 * max(curve["t"][-1] for curve in pair)) if pair else 0
        )
        self.slider.setValue(0)
        self.read(0)

    def pause(self):
        self.timer.stop()
        self.button.setText("Play")

    def toggle(self):
        if self.timer.isActive():
            self.pause()
            return
        if self.slider.value() >= self.slider.maximum():
            self.slider.setValue(0)
        self.previous = monotonic()
        self.timer.start()
        self.button.setText("Pause")

    def tick(self):
        now = monotonic()
        speed = [1, 2, 5, 10][self.speed.currentIndex()]
        self.slider.setValue(
            self.slider.value() + round((now - self.previous) * 1000 * speed)
        )
        self.previous = now
        if self.slider.value() >= self.slider.maximum():
            self.pause()

    def read(self, value):
        if not self.pair:
            self.clock.clear()
            return
        t = value / 1000
        self.cursor.setValue(t)

        def altitude(curve):
            if t > curve["t"][-1] + 0.0005:
                return "—"
            return f"{np.interp(t, curve['t'], curve['h']):.1f} m"

        text = f"T+{t:06.2f} s   Project {altitude(self.pair[0])}"
        if len(self.pair) > 1:
            text += f"   Weather {altitude(self.pair[1])}"
        self.clock.setText(text)
