"""Attitude model and flight instruments for the Qt console."""

import math
from xml.etree import ElementTree as ET

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (
    QColor,
    QFont,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QPolygonF,
    QRadialGradient,
)
from PySide6.QtWidgets import QComboBox, QLabel, QHBoxLayout, QVBoxLayout, QWidget

from orientation import Orientation, path_angles, swing

CYAN = "#50e6ce"
GOLD = "#ffd35a"
BG = "#101d2c"


def _value(text, fallback=0.0):
    try:
        v = float(text)
        return v if math.isfinite(v) and abs(v) < 10000 else fallback
    except (ValueError, TypeError):
        return fallback


def _paint(node, default):
    for key in ("appearance/paint", "color"):
        c = node.find(key)
        if c is not None and all(x in c.attrib for x in ("red", "green", "blue")):
            return tuple(
                min(255, max(0, int(_value(c.get(k)))))
                for k in ("red", "green", "blue")
            )
    return default


def silhouette(root):
    """Only outer surfaces of the inline stack, normalized to a unit canvas."""
    nodes = [
        e
        for e in root.findall("rocket/subcomponents/stage/subcomponents/*")
        if e.tag in ("nosecone", "bodytube", "transition")
    ][:80]
    scale = sum(max(0, _value(e.findtext("length"))) for e in nodes)
    if scale < 1e-8:
        return [], []
    shell, fins = [], []
    offset = 0.0
    previous = next(
        (
            _value(e.findtext("radius")) / scale
            for e in nodes
            if _value(e.findtext("radius")) > 0
        ),
        0.03,
    )
    for part in nodes:
        size = max(0, _value(part.findtext("length"))) / scale
        if not size:
            continue
        nose = part.tag == "nosecone"
        radius = _value(part.findtext("radius"), previous * scale) / scale
        aft = _value(part.findtext("aftradius"), radius * scale) / scale
        front = _value(part.findtext("foreradius"), radius * scale) / scale
        if not (0 <= aft <= 1 and 0 <= front <= 1):
            return [], []
        color = _paint(part, (44, 201, 189) if nose else (208, 223, 236))
        profile = [(0, front), (1, aft)]
        if nose:
            # Smooth decorative taper for curved exterior profiles.
            profile = [
                (u, aft * (u if part.findtext("shape") == "conical" else u * (2 - u)))
                for u in np.linspace(0, 1, 24)
            ]
        shell.append(([(0.5 - offset - size * u, r) for u, r in profile], color))
        for group in part.findall("subcomponents/*"):
            if len(fins) >= 80:
                break
            if group.tag == "freeformfinset":
                shape = [
                    (_value(v.get("x")), _value(v.get("y")))
                    for v in group.findall("finpoints/point")[:256]
                ]
            elif group.tag == "trapezoidfinset":
                a, b, c, h = [
                    _value(group.findtext(k))
                    for k in ("rootchord", "tipchord", "sweeplength", "height")
                ]
                shape = [(0, 0), (c, h), (c + b, h), (a, 0)]
            else:
                continue
            if len(shape) < 3 or max(abs(v) for xy in shape for v in xy) > scale * 2:
                continue
            start = _value(group.findtext("position")) / scale
            if (
                group.find("position") is not None
                and group.find("position").get("type") == "bottom"
            ):
                start += size - shape[-1][0] / scale
            if abs(start) > 2:
                continue
            count = min(16, max(1, int(_value(group.findtext("fincount"), 1))))
            angle = math.radians(_value(group.findtext("rotation")))
            for j in range(count):
                az = angle + j * math.tau / count
                d = np.array([0, math.cos(az), math.sin(az)])
                pts = np.array(
                    [
                        [0.5 - offset - start - x / scale, 0, 0] + (aft + y / scale) * d
                        for x, y in shape
                    ]
                )
                fins.append(
                    (
                        pts,
                        d,
                        _paint(group, (50, 193, 187) if j % 2 == 0 else (66, 108, 149)),
                    )
                )
        previous = aft
        offset += size
    return shell, fins


class Attitude(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(190, 215)
        self.filter = QComboBox()
        self.filter.addItems(["Raw", "Smoothed", "Kalman"])
        self.filter.setAccessibleName("Attitude display")
        self.filter.setToolTip("Display only · Raw turns filtering off. Smoothed uses quaternion "
                               "interpolation. Kalman adapts to the packet interval.")
        self.filter.currentIndexChanged.connect(self.change_filter)
        self._input = None
        self._owner = None
        self.zoom = 1.0
        self.mode = "Preview"
        self.angles = None
        self.demo_time = None
        self.phase = ""
        self.measured = self.recovered = False
        self.orbit, self.elevation = 22.0, 18.0
        self.mesh = self._model_mesh()
        self.normals = None
        self.setCursor(Qt.OpenHandCursor)
        self.setToolTip("Drag to orbit · Double-click to reset")

    def panel(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QHBoxLayout()
        title = QLabel("ATTITUDE")
        title.setObjectName("section")
        row.addWidget(title)
        row.addStretch()
        row.addWidget(self.filter)
        layout.addLayout(row)
        layout.addWidget(self, 1)
        return panel

    def change_filter(self):
        self._owner = None
        if self._input is not None:
            callback, obj, value = self._input
            callback(obj, value)

    def filtered(self, owner, count, sample):
        # Cache by sample index, never by paint frame or playback speed.
        mode = self.filter.currentIndex()
        if not mode:
            return self.angles
        if owner is not self._owner:
            self._owner = owner
            self._history = []
            self._filter = Orientation(mode)
        for i in range(len(self._history), count):
            self._history.append(self._filter.step(*sample(i)))
        return self._history[count-1]

    def mousePressEvent(self, e):
        self.origin = e.position()
        self.start = self.orbit, self.elevation

    def mouseMoveEvent(self, e):
        if e.buttons() and hasattr(self, "origin"):
            diff = e.position() - self.origin
            self.orbit = self.start[0] + diff.x() * 0.65
            self.elevation = max(-82, min(82, self.start[1] + diff.y() * 0.55))
            self.update()

    def mouseDoubleClickEvent(self, e):
        self.orbit, self.elevation = 22.0, 18.0
        self.zoom = 1.0
        self.update()

    def paintEvent(self, event):
        qp = QPainter(self)
        qp.setRenderHint(QPainter.Antialiasing)
        qp.fillRect(self.rect(), QColor(BG))
        if not self.angles or not all(map(math.isfinite, self.angles)):
            qp.setPen(QColor("#9cb3c7"))
            qp.drawText(self.rect(), Qt.AlignCenter, "Waiting for attitude")
        else:
            self.draw(qp, *self.angles)
            qp.resetTransform()
            qp.setPen(QColor(CYAN))
            qp.drawText(10, 18, self.phase)
            qp.setPen(QColor("#bbd0df"))
            qp.drawText(QRectF(0, 4, self.width() - 10, 18), Qt.AlignRight,
                        self.filter.currentText().upper())
        qp.end()

    @staticmethod
    def _flame(qp, transform, cx, cy, size, t):
        # Project a layered, flickering sprite along the current view of the mesh.
        dx, dy = -transform[:2, 0]
        extent = math.hypot(dx, dy)
        qp.save()
        qp.translate(cx + 0.86 * dx * size, cy + 0.86 * dy * size)
        qp.rotate(math.degrees(math.atan2(dy, dx)))
        qp.scale(size, size)
        glow = QRadialGradient(QPointF(0.13 * extent, 0), 0.34)
        glow.setColorAt(0, QColor(255, 186, 54, 192))
        glow.setColorAt(1, QColor(255, 94, 8, 0))
        qp.setPen(Qt.NoPen)
        qp.setBrush(glow)
        qp.drawEllipse(QPointF(0.13 * extent, 0), 0.34, 0.34)
        flicker = 0.59 + 0.075 * math.sin(31 * t) + 0.045 * math.sin(49 * t)
        for factor, width, color in (
            (1, 0.098, "#ff5821"),
            (0.77, 0.078, "#ffa526"),
            (0.48, 0.056, "#fff4bc"),
        ):
            length = max(0.04, factor * flicker * extent)
            bend = 0.035 * factor * math.sin(27 * t + factor)
            path = QPainterPath(QPointF(-0.015, -width))
            path.cubicTo(
                length * 0.42,
                -width * 1.4,
                length * 0.68,
                bend - width * 0.32,
                length,
                bend,
            )
            path.cubicTo(
                length * 0.61,
                bend + width * 0.43,
                length * 0.33,
                width * 1.5,
                -0.015,
                width,
            )
            path.closeSubpath()
            qp.fillPath(path, QColor(color))
        qp.restore()

    @staticmethod
    def _canopy(qp, camera, attach, scale, elapsed, stretch, opening, landed):
        """Render a segmented fabric dome in the same camera as the payload."""
        t = elapsed
        sway = np.array([.12 * math.sin(1.7*t), .07 * math.sin(2.1*t), 1.])
        sway /= np.linalg.norm(sway)
        center = sway * (scale * .93 * stretch)
        radius = scale * (.075 + .925 * opening) * (1 + .022 * math.sin(3.4*t))
        rise = scale * (.34 + .42 * opening)
        if landed:
            center = scale * np.array([.87, .25, -.09])
            radius, rise = .49 * scale, .13 * scale
        # Vented apex, scalloped skirt and bowed gores. Sort faces by camera depth.
        seams = 14
        a = np.linspace(0, math.tau, seams * 4 + 1) + .19 * t
        u = np.linspace(.085, math.pi / 2, 9)[:, None]
        bow = np.sin(np.arange(len(a)) * math.pi / 4)**2
        r = radius * np.sin(u) * (1 + .035 * bow)
        z = rise * np.cos(u) - .07 * radius * bow * np.sin(u)**5
        if landed:
            z += .07 * scale * np.sin(5*a) * np.sin(u)
        mesh = np.stack((r * np.cos(a), r * np.sin(a), z), axis=-1)
        if not landed:
            mesh[:, :, 2] -= mesh[:, :, :2] @ sway[:2]
        pts = (mesh + center) @ camera.T
        pts[:, :, :2] += attach
        qp.save()
        qp.setPen(QPen(QColor(206, 230, 245, 150), .85))
        for x, y, _ in pts[-1, ::4]:
            cord = QPainterPath(QPointF(*attach))
            cord.quadTo((attach[0]+x)/2, (attach[1]+y)/2 +
                        scale * (.24 if landed else .13*(1-stretch)), x, y)
            qp.drawPath(cord)
        faces = np.stack((pts[:-1,:-1], pts[:-1,1:], pts[1:,1:], pts[1:,:-1]), axis=2)
        faces = faces.reshape(-1, 4, 3)
        normals = np.cross(faces[:,3]-faces[:,0], faces[:,1]-faces[:,0])
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-8)
        normals[normals[:, 2] < 0] *= -1
        shade = .56 + .55 * np.maximum(0, normals @ [-.4, -.7, .58])
        fabric = np.where(((np.arange(len(faces)) // 4) % 2)[:,None],
                          [232, 242, 255], [255, 101, 36])
        colors = np.clip(fabric * shade[:,None], 0, 255).astype(int).tolist()
        for i in np.argsort(faces[:,:,2].mean(axis=1)):
            col = QColor(*colors[i])
            qp.setPen(QPen(col, .9))
            qp.setBrush(col)
            qp.drawPolygon(QPolygonF([QPointF(x,y) for x,y,_ in faces[i]]))
        qp.setBrush(Qt.NoBrush)
        qp.setPen(QPen(QColor(40, 50, 68, 128), .75))
        for panel in pts.transpose(1,0,2)[::4]:
            if panel[-1,2] >= pts[-1,:,2].mean():
                qp.drawPolyline(QPolygonF([QPointF(x,y) for x,y,_ in panel]))
        qp.restore()

    def draw(self, qp, roll, pitch, yaw):
        w, h = self.width(), self.height() * 0.70
        cx, cy = w / 2, h / 2
        size = min(w * 0.40, (h - 22) * 0.46)
        # Use the playback clock, including on pause, reverse seeks and frame skips.
        t = self.demo_time
        recovery = self.phase == "PARACHUTE"
        landed = self.phase == "LANDED" and self.recovered
        stretch = opening = 0.
        if t is not None:
            if recovery or landed:
                def smooth(u):
                    u = min(1., max(0., u))
                    return u*u*(3 - 2*u)

                stretch = smooth(t / .43)
                opening = smooth((t - .32) / .85)
                if landed:
                    stretch = opening = 1.
            if self.phase in ("PRELAUNCH", "BOOST"):
                cy = (h - 22) * 0.42
                size = min(w * 0.29, (h - 22) * 0.345)
            elif self.phase == "COAST":
                settle = min(1.0, max(0.0, (t) / 0.55))
                cy = (h - 22) * 0.42 * (1 - settle) + cy * settle
                size = min(w * 0.29, (h - 22) * 0.345) * (1 - settle) + size * settle
            elif recovery or landed:
                cy += (h - 20) * .15 * stretch
                size = size * (1 - stretch) + min(w * .29, (h-22) * .21) * stretch
                if landed:
                    cx -= .13*w
                elif not self.measured:
                    cx -= .033*w*math.sin(t*1.7)*stretch
        size *= self.zoom
        qp.save()
        qp.setClipRect(QRectF(0, 0, w, h - 19))
        r, p, y, az, el = np.radians([roll, pitch, yaw, self.orbit, self.elevation])
        co, si = math.cos, math.sin
        # East, north, up. Positive pitch lifts the nose, yaw is clockwise from north.
        forward = np.array([si(y) * co(p), co(y) * co(p), si(p)])
        left = np.array([-co(y), si(y), 0])
        up = np.cross(forward, left)
        body = np.column_stack(
            (forward, left * co(r) + up * si(r), up * co(r) - left * si(r))
        )
        camera = np.array(
            [
                [co(az), si(az), 0],
                [si(az) * si(el), -co(az) * si(el), -co(el)],
                [si(az) * co(el), -co(az) * co(el), si(el)],
            ]
        )

        qp.setPen(QPen(QColor("#30485e"), 1))
        for radius in (0.55, 1.0):
            qp.drawEllipse(QPointF(cx, cy), size * radius, size * radius * abs(si(el)))
        qp.setFont(QFont("Segoe UI", 9))
        for i, letter in enumerate("NESW"):
            a = i * math.pi / 2
            dx, dy, _ = camera @ [si(a), co(a), 0]
            qp.setPen(QColor("#97acbf"))
            qp.drawText(
                QRectF(cx + size * dx - 10, cy + size * dy - 10, 20, 20),
                Qt.AlignCenter,
                letter,
            )
        transform = camera @ body
        if t is not None and self.phase == "BOOST":
            self._flame(qp, transform, cx, cy, size, t)
        if stretch:
            attach = np.array([cx, cy]) + size * transform[:2,0] * .72
            scale = min(w * .29, (h - 22) * .255) * self.zoom
            self._canopy(qp, camera, attach, scale, t, stretch, opening, landed)
        if self.normals is None:
            self.mesh = [(np.asarray(face), color) for face, color in self.mesh]
            first = np.asarray([face[:3] for face, _ in self.mesh])
            normals = np.cross(first[:, 1] - first[:, 0], first[:, 2] - first[:, 0])
            self.normals = (
                normals / np.maximum(1e-9, np.linalg.norm(normals, axis=1))[:, None]
            )
            self.colors = np.asarray([rgb for _, rgb in self.mesh])
        normals = self.normals @ transform.T
        normals[normals[:, 2] < 0] *= -1
        light = 0.55 + 0.52 * np.maximum(0, normals @ [-0.35, -0.72, 0.6])
        colors = np.clip(self.colors * light[:, None], 0, 255).astype(int)
        surfaces = []
        for (vertices, _), rgb in zip(self.mesh, colors):
            xyz = vertices @ transform.T
            color = QColor(*map(int, rgb))
            xy = xyz[:, :2] * size + [cx, cy]
            surfaces.append((xyz[:, 2].mean(), xy.ravel().tolist(), color))
        for _, xy, color in sorted(surfaces, key=lambda item: item[0]):
            qp.setBrush(QColor(color))
            qp.setPen(QPen(QColor(color), 1))
            qp.drawPolygon(
                QPolygonF([QPointF(x, y) for x, y in zip(xy[::2], xy[1::2])])
            )
        qp.restore()
        qp.setPen(QColor("#8ca8be"))
        qp.drawText(QRectF(0, h - 19, w, 18), Qt.AlignCenter, self.mode)
        hh = self.height() - h - 14
        qp.save()
        qp.setClipRect(QRectF(0, h + 10, w, hh))
        qp.translate(w / 2, h + 10 + hh / 2)
        # Fold equivalent over-vertical pitch into the horizon range.
        if abs(pitch) > 90:
            pitch = math.copysign(180-abs(pitch), pitch)
        qp.rotate(-roll)
        qp.translate(0, min(90, max(-90, pitch)) * hh / 180)
        qp.fillRect(QRectF(-w, -2 * hh - w, 2 * w, 2 * hh + w), QColor("#326999"))
        qp.fillRect(QRectF(-w, 0, 2 * w, 2 * hh + w), QColor("#765443"))
        qp.setPen(QPen(QColor("#e7f4ff"), 2))
        qp.drawLine(-w, 0, w, 0)
        for i in range(-90, 91, 30 if hh < 160 else 15):
            if i:
                z = -i * hh / 180
                qp.drawLine(QPointF(-24, z), QPointF(24, z))
                qp.drawText(QPointF(32, z + 4), str(i))
        qp.restore()
        qp.translate(w / 2, h + 10 + hh / 2)
        qp.setPen(QPen(QColor(GOLD), 3))
        qp.setBrush(Qt.NoBrush)
        qp.drawEllipse(QPointF(0, 0), 5, 5)
        for direction in (-1, 1):
            qp.drawLine(12 * direction, 0, 54 * direction, 0)

    @staticmethod
    def _model_mesh():
        # Decorative display mesh in normalized coordinates, local +X forward.
        faces = []
        steel, orange, ink = (205, 225, 242), (255, 120, 45), (46, 84, 116)
        count = 16

        def ring(x, radius):
            return [
                (x, radius * math.cos(a), radius * math.sin(a))
                for a in np.arange(count) * math.tau / count
            ]

        previous = ring(-0.86, 0.105)
        faces.append((previous, ink))
        for x, radius, color in [
            (-0.73, 0.125, ink),
            (-0.58, 0.125, orange),
            (0.28, 0.125, steel),
            (0.36, 0.125, ink),
            (0.56, 0.125, steel),
            (0.78, 0.09, orange),
            (1.0, 0.0, orange),
        ]:
            current = ring(x, radius)
            for j in range(count):
                face = [previous[j - 1], previous[j], current[j], current[j - 1]]
                faces.append((face, ink if j == 1 and color == steel else color))
            previous = current
        for i in range(4):
            a = i * math.pi / 2
            face = [
                (x, r * math.cos(a), r * math.sin(a))
                for x, r in [(-0.8, 0.105), (-0.89, 0.31), (-0.73, 0.31), (-0.43, 0.11)]
            ]
            faces.append((face, orange if i == 1 else ink))
        return faces

    def wheelEvent(self, event):
        self.zoom = max(
            0.45, min(3, self.zoom * 1.12 ** (event.angleDelta().y() / 120))
        )
        self.update()

    def project(self, xml):
        self.mesh = self._model_mesh()
        self.normals = None
        if xml:
            shell, fins = silhouette(ET.fromstring(xml))
            faces = []
            theta = np.arange(12) * math.tau / 12
            for profile, color in shell:
                previous = None
                for x, r in (
                    profile[::4] + [profile[-1]] if len(profile) > 2 else profile
                ):
                    ring = (
                        np.column_stack(
                            (np.full(12, x), r * np.cos(theta), r * np.sin(theta))
                        )
                        * 1.86
                    )
                    if previous is not None:
                        for j in range(12):
                            faces.append(
                                (
                                    [
                                        previous[j - 1],
                                        previous[j],
                                        ring[j],
                                        ring[j - 1],
                                    ],
                                    color,
                                )
                            )
                    previous = ring
            if faces:
                self.mesh = faces + [(pts * 1.86, c) for pts, _, c in fins]
        self.update()

    def show_state(self, t, phase, elapsed, angles=None, velocity=None, recovered=False):
        self._input = None
        self.measured = False
        self.recovered = recovered
        self.phase = phase
        self.demo_time = elapsed
        if angles is not None and all(
            v is not None and math.isfinite(v) for v in angles
        ):
            self.measured = True
            self.angles = angles
            self.mode = "Measured  /  R %.0f°   P %.0f°   Y %.0f°" % tuple(angles)
        elif (
            velocity is not None
            and np.isfinite(velocity).all()
            and phase not in ("PRELAUNCH", "LANDED", "PARACHUTE")
        ):
            x, y, z = velocity
            self.angles = path_angles(x, y, z)
            self.mode = "Path orientation  ·  illustrative"
        else:
            self.angles = swing(max(0, elapsed)) if phase == "PARACHUTE" else (0, 90, 0)
            self.mode = "Preview  ·  drag to orbit"
            if phase == "PARACHUTE":
                step = "Line stretch" if elapsed < .32 else "Inflating" if elapsed < 1.17 else "Under canopy"
                self.mode = step + "  ·  illustrative"
            elif recovered and phase == "LANDED":
                self.mode = "Touchdown  ·  illustrative"
        self.update()

    def preview_rod(self, rod=None):
        self.show_state(0, "PRELAUNCH", 0)
        if rod:
            self.angles = (0, rod["elevation"], rod["heading"])
            self.mode = "Rod  /  %.1f° elevation  ·  %05.1f°" % self.angles[1:]
            self.update()

    def playback(self, curve, t):
        if t <= 0:
            self.preview_rod(curve.get("rod"))
            return
        phase, when = "PRELAUNCH", 0
        deployed = False
        for stamp, key, _ in curve.get("events", []):
            if stamp > t + 0.0005:
                break
            state = {
                "LIFTOFF": "BOOST",
                "BURNOUT": "COAST",
                "RECOVERY_DEVICE_DEPLOYMENT": "PARACHUTE",
                "GROUND_HIT": "LANDED",
                "SIMULATION_END": "ENDED",
            }.get(key)
            deployed |= state == "PARACHUTE"
            if state and phase != "LANDED":
                phase, when = state, stamp
        if phase == "PRELAUNCH":
            self.preview_rod(curve.get("rod"))
            return
        i = max(1, min(len(curve["t"]) - 1, np.searchsorted(curve["t"], t)))
        velocity = [curve[k][i] - curve[k][i - 1] for k in ("x", "y", "h")]
        self.show_state(t, phase, t - when, velocity=velocity, recovered=deployed)
        self._input = (self.playback, curve, t)
        if phase in ("LANDED", "ENDED"):
            return

        def pose(j):
            time = curve["t"][j]
            if not j:
                return time, (0, 90, 0), "pad"
            delta = [curve[k][j] - curve[k][j-1] for k in ("x", "y", "h")]
            return time, path_angles(*delta), "path"

        if phase == "PARACHUTE" and self.filter.currentIndex():
            # The canopy is animated independently of the simulator output rate.
            start = max(0, t - when)
            if getattr(self, "_deployment", None) != when:
                self._deployment = when
                self._owner = None
            self.angles = self.filtered(curve, int(start*30)+1,
                                        lambda j: (j/30, swing(j/30), "canopy"))
        else:
            if getattr(self, "_deployment", None) is not None:
                self._owner = self._deployment = None
            self.angles = self.filtered(curve, i+1, pose)

    def telemetry(self, tr, stale):
        if not tr.rows or stale:
            self._input = None
            self.angles = None
            self.update()
            return
        row = tr.rows[-1]
        t = tr.points[-1][0]
        phase = {
            "BURNOUT": "COAST",
            "LIFTOFF": "BOOST",
            "GROUND_HIT": "LANDED",
            "SIMULATION_END": "ENDED",
        }.get(tr.phase.upper(), tr.phase.upper())
        if phase == "ENDED" and tr.recovery is not None and any(
            "GROUND_HIT" in event.upper() or "LANDED" in event.upper()
            for _, event in tr.events
        ):
            phase = "LANDED"
        if t <= 0 and phase == "BOOST":
            phase = "PRELAUNCH"
        start = tr.points[tr.start][0]
        if tr.recovery is not None and phase not in ("LANDED", "ENDED"):
            phase, start = "PARACHUTE", tr.recovery
        velocity = (
            np.subtract(tr.points[-1][1:], tr.points[-2][1:])
            if len(tr.points) > 1 and t - tr.points[-2][0] <= 2
            else None
        )
        self.show_state(
            t,
            phase[:13],
            t - start,
            tuple(row[k] for k in ("roll", "pitch", "yaw")),
            velocity,
            recovered=tr.recovery is not None,
        )
        self._input = (self.telemetry, tr, stale)
        if not self.measured and phase in ("PRELAUNCH", "LANDED", "ENDED"):
            return

        def pose(i):
            time = tr.points[i][0]
            values = tuple(tr.rows[i][key] for key in ("roll", "pitch", "yaw"))
            if None not in values:
                return time, values, "measured"
            if tr.recovery is not None and time >= tr.recovery:
                return time, swing(time - tr.recovery), "canopy"
            if i and time - tr.points[i-1][0] <= 2:
                delta = np.subtract(tr.points[i][1:], tr.points[i-1][1:])
                if np.isfinite(delta).all():
                    return time, path_angles(*delta), "path"
            return time, (0, 90, 0), "preview"

        self.angles = self.filtered(tr, len(tr.rows), pose)
        if self.measured:
            self.mode = "Measured  /  R %.0f°   P %.0f°   Y %.0f°" % self.angles
