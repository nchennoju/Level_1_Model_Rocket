"""Embedded Cesium display for paired simulations and live/replayed observations."""

import json
import os
import time
import zipfile

import numpy as np
from PySide6.QtCore import QTimer, QUrl
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from earth_assets import Assets

try:
    from PySide6.QtWebEngineCore import (
        QWebEnginePage,
        QWebEngineProfile,
        QWebEngineUrlRequestInterceptor,
    )
    from PySide6.QtWebEngineWidgets import QWebEngineView

    class LocalOnly(QWebEngineUrlRequestInterceptor):
        def __init__(self, profile, url):
            super().__init__(profile)
            self.url = url

        def interceptRequest(self, info):
            target = info.requestUrl()
            if target.scheme() not in (
                "blob",
                "data",
                "about",
            ) and not target.toString().startswith(self.url):
                info.block(True)

except ImportError:
    QWebEngineView = None


def coordinates(value):
    try:
        lat, lon = map(float, value)
        if abs(lat) <= 90 and abs(lon) <= 180:
            return lat, lon
    except (TypeError, ValueError, OverflowError):
        pass
    return None


def points(arr, limit=900):
    if arr is None:
        return []
    p = np.asarray(arr, dtype=float).T
    if p.size == 0 or not np.isfinite(p).all():
        return []
    if len(p) > limit:
        p = p[np.linspace(0, len(p) - 1, limit, dtype=int)]
    return p.round(3).tolist()


def pieces(arr):
    if arr is None:
        return []
    good = np.isfinite(arr).all(axis=0)
    edges = np.flatnonzero(np.diff(np.r_[False, good, False]))
    return [points(arr[:, a:b]) for a, b in zip(edges[::2], edges[1::2]) if b - a > 1][
        -80:
    ]


class Globe(QWidget):
    def __init__(self, local, angle, plan=None):
        super().__init__()
        self.assets = None
        self.web = None
        self.ready = False
        self.busy = False
        self.ref = None
        self.frame = None
        self.last_key = None
        self.sequence = 0
        self.dialog = None
        self.local = local
        self.angle = angle
        self.plan = plan
        self.mode = QComboBox()
        self.mode.addItems(["3D Earth", "Local 3D"])
        self.mode.setToolTip("Offline Cesium · Natural Earth imagery")
        self.expand = QPushButton("Expand")
        self.expand.clicked.connect(self.fullscreen)
        self.status = QLabel("Waiting for run")
        self.status.setObjectName("caption")
        self.status.setMinimumWidth(0)
        self.stack = QStackedWidget()
        self.stack.addWidget(local)
        self.layout_box = QVBoxLayout(self)
        self.layout_box.setContentsMargins(0, 0, 0, 0)
        self.bar = QHBoxLayout()
        self.bar.addWidget(self.mode)
        self.bar.addWidget(self.status, 1)
        self.bar.addWidget(angle, 1)
        if plan is not None:
            self.bar.addWidget(plan)
        self.bar.addWidget(self.expand)
        self.layout_box.addLayout(self.bar)
        self.layout_box.addWidget(self.stack, 1)
        self.timer = QTimer(self)
        self.timer.setInterval(125)
        self.timer.timeout.connect(self.flush)
        self.mode.currentIndexChanged.connect(self.change)
        self.change()

    def showEvent(self, event):
        super().showEvent(event)
        self.timer.start()

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)

    def fullscreen(self):
        if self.dialog:
            return
        dialog = QDialog(self.window())
        self.dialog = dialog
        dialog.setWindowTitle("V3 / Earth")
        box = QVBoxLayout(dialog)
        back = QPushButton("Return to console   ·   Esc")
        back.clicked.connect(dialog.accept)
        box.addWidget(back)
        box.addWidget(self.stack, 1)
        dialog.finished.connect(self.restore)
        dialog.showFullScreen()

    def restore(self, *_):
        self.layout_box.addWidget(self.stack, 1)
        self.dialog.deleteLater()
        self.dialog = None

    def change(self, *_):
        globe = self.mode.currentIndex() == 0
        self.status.setVisible(globe)
        self.angle.setVisible(not globe)
        if self.plan is not None:
            self.plan.setVisible(not globe)
        if not globe or not self.ready or self.frame is None:
            self.stack.setCurrentWidget(self.local)
        else:
            self.stack.setCurrentWidget(self.web)
        if globe and self.web is None:
            self.status.setText("Loading…" if self.frame else "Awaiting site")

    def fallback(self, reason):
        self.mode.setCurrentIndex(1)
        self.mode.setToolTip(reason + " · Select 3D Earth to retry")
        self.ready = False
        self.busy = False
        if self.web:
            self.stack.removeWidget(self.web)
            self.web.deleteLater()
            self.web = None
        self.last_key = None

    def open(self):
        if QWebEngineView is None or os.getenv("QT_QPA_PLATFORM") == "offscreen":
            self.fallback("Qt WebEngine unavailable")
            return
        if self.assets is None:
            try:
                self.assets = Assets()
            except (OSError, KeyError, zipfile.BadZipFile):
                self.fallback("Offline globe assets unavailable")
                return
        self.web = QWebEngineView()
        profile = QWebEngineProfile(self.web)
        self.guard = LocalOnly(profile, self.assets.url)
        profile.setUrlRequestInterceptor(self.guard)
        self.web.setPage(QWebEnginePage(profile, self.web))
        self.stack.addWidget(self.web)
        self.started = time.monotonic()
        self.status.setText("Loading…")
        self.web.load(QUrl(self.assets.url))

    def shutdown(self):
        self.timer.stop()
        if self.dialog:
            self.dialog.close()
        if self.web:
            self.web.stop()
        if self.assets:
            self.assets.close()
            self.assets = None

    def present(
        self,
        ref,
        base=None,
        *,
        origin=None,
        marker=None,
        blue=None,
        truth=None,
        pink=None,
        rings=(),
        cloud=None,
    ):
        site = coordinates(origin) or coordinates(ref.get("site") if ref else None)
        if ref is not self.ref or site != getattr(self, "site", None):
            self.sequence += 1
            self.site = site
            self.ref = ref
            self.last_key = None
            if site and ref:

                def curve(row):
                    return points([row[k] for k in ("x", "y", "h")])

                self.fixed = dict(
                    site=site,
                    gray=curve(base or ref),
                    yellow=curve(ref) if base else [],
                )
        if not site or not ref:
            self.frame = None
            self.stack.setCurrentWidget(self.local)
            self.status.setText("No site" if ref else "Awaiting run")
            if self.ready and self.last_key is not None:
                self.web.page().runJavaScript("window.draw(null)")
            self.last_key = None
            return
        if self.ready:
            self.status.setText("Offline")
        self.frame = (marker, blue, pink, rings, cloud, truth)

    def flush(self):
        if self.mode.currentIndex() or self.frame is None:
            return
        if not self.web:
            self.open()
            return
        if not self.ready and time.monotonic() - self.started > 24:
            self.fallback("Earth timed out")
            return
        if self.busy:
            return
        page = self.web.page()
        self.busy = True
        if not self.ready:
            page.runJavaScript("window.stage || 'loading'", self.loaded)
            return
        if self.stack.currentWidget() is self.local:
            self.stack.setCurrentWidget(self.web)
        marker, blue, pink, rings, cloud, truth = self.frame
        pos = points(np.asarray(marker).reshape(3, 1)) if marker is not None else []
        data = dict(
            key=self.sequence,
            marker=pos[0] if pos else None,
            blue=pieces(blue),
            truth=points(truth),
            pink=points(pink),
            rings=[points(r) for r in rings],
            cloud=points(cloud),
        )
        if self.sequence != self.last_key:
            data.update(self.fixed)
            self.last_key = self.sequence
        payload = json.dumps(data, allow_nan=False, separators=(",", ":"))
        page.runJavaScript(
            "if(window.stage==='ready')window.draw(" + payload + ");window.stage",
            self.loaded,
        )

    def loaded(self, stage):
        self.busy = False
        if stage == "failed":
            self.fallback("Cesium or WebGL unavailable")
        elif stage == "ready" and not self.ready:
            self.ready = True
            self.status.setText("Offline")
            self.change()
