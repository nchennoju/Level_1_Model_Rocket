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
from PySide6.QtWidgets import QWidget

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
        self.zoom = 1.0
        self.mode = "Preview"
        self.angles = None
        self.demo_time = None
        self.phase = ""
        self.orbit, self.elevation = 22.0, 18.0
        self.mesh = self._model_mesh()
        self.normals = None
        self.setCursor(Qt.OpenHandCursor)
        self.setToolTip("Drag to orbit · Double-click to reset")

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
            qp.drawText(QRectF(0, 4, self.width() - 10, 18), Qt.AlignRight, "ATTITUDE")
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
    def _canopy(qp, transform, cx, cy, size, h, w, elapsed, opening, az):
        # Draw the illustrative canopy in the upper part of the attitude display.
        if opening <= 0:
            return
        qp.save()
        attach = QPointF(
            cx + size * transform[0, 0] * 0.12, cy + size * transform[1, 0] * 0.12
        )
        radius = min(w * 0.30, h * 0.27) * (0.13 + 0.87 * opening)
        sway = math.sin(elapsed * 1.8) * math.cos(az)
        x = cx + radius * 0.16 * sway
        y = cy + (h * 0.32 - cy) * opening
        qp.setPen(QPen(QColor(209, 231, 245, 190), 1))
        for f in (-1, -0.74, -0.4, 0, 0.4, 0.74, 1):
            qp.drawLine(
                attach, QPointF(x + radius * f, y + radius * 0.09 * (1 - f * f))
            )
        qp.translate(x, y)
        # Seven bowed panels with curved seams, alternating fabric and highlights.
        for i in range(7):
            u, v = -1 + 2 * i / 7, -1 + 2 * (i + 1) / 7
            path = QPainterPath(QPointF(0, -radius * 0.75))
            path.cubicTo(
                radius * 0.72 * u,
                -radius * 0.75,
                radius * u,
                -radius * 0.34,
                radius * u,
                radius * 0.09 * (1 - u * u),
            )
            path.quadTo(
                radius * (u + v) / 2,
                radius * (0.02 - 0.09 * ((u + v) / 2) ** 2),
                radius * v,
                radius * 0.09 * (1 - v * v),
            )
            path.cubicTo(
                radius * v,
                -radius * 0.34,
                radius * 0.72 * v,
                -radius * 0.75,
                0,
                -radius * 0.75,
            )
            gradient = QLinearGradient(0, -radius * 0.75, 0, radius * 0.12)
            colors = (
                ("#ffc268", "#ff5d2b", "#aa2824")
                if i % 2 == 0
                else ("#ffffff", "#e6effb", "#91a8c2")
            )
            for pos, col in zip((0, 0.56, 1), colors):
                gradient.setColorAt(pos, QColor(col))
            qp.setPen(QPen(QColor(46, 42, 47, 115), 0.8))
            qp.setBrush(gradient)
            qp.drawPath(path)
        qp.restore()

    def draw(self, qp, roll, pitch, yaw):
        w, h = self.width(), self.height() * 0.70
        cx, cy = w / 2, h / 2
        size = min(w * 0.40, (h - 22) * 0.46)
        # Use the playback clock, including on pause, reverse seeks and frame skips.
        t = self.demo_time
        opening = 0.0
        if t is not None:
            if self.phase == "PARACHUTE":
                u = min(1.0, max(0.0, (t) / 0.95))
                opening = u * u * (3 - 2 * u)
            if self.phase in ("PRELAUNCH", "BOOST"):
                cy = (h - 22) * 0.42
                size = min(w * 0.29, (h - 22) * 0.345)
            elif self.phase == "COAST":
                settle = min(1.0, max(0.0, (t) / 0.55))
                cy = (h - 22) * 0.42 * (1 - settle) + cy * settle
                size = min(w * 0.29, (h - 22) * 0.345) * (1 - settle) + size * settle
            elif self.phase == "PARACHUTE":
                cy += h * 0.18 * opening
                size = size * (1 - opening) + min(w * 0.32, h * 0.205) * opening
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
        if opening:
            self._canopy(qp, transform, cx, cy, size, h, w, t, opening, az)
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
        qp.translate(cx, h + 10 + hh / 2)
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
        qp.translate(cx, h + 10 + hh / 2)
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

    def show_state(self, t, phase, elapsed, angles=None, velocity=None):
        self.phase = phase
        self.demo_time = elapsed
        if angles is not None and all(
            v is not None and math.isfinite(v) for v in angles
        ):
            self.angles = angles
            self.mode = "Measured  /  R %.0f°   P %.0f°   Y %.0f°" % tuple(angles)
        elif (
            velocity is not None
            and np.isfinite(velocity).all()
            and phase not in ("PRELAUNCH", "LANDED", "PARACHUTE")
        ):
            x, y, z = velocity
            self.angles = (
                0,
                math.degrees(math.atan2(z, math.hypot(x, y))),
                math.degrees(math.atan2(x, y)),
            )
            self.mode = "Path orientation  ·  illustrative"
        else:
            self.angles = (0, 82 if phase == "PARACHUTE" else 90, 0)
            self.mode = "Preview  ·  drag to orbit"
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
            if state and phase != "LANDED":
                phase, when = state, stamp
        if phase == "PRELAUNCH":
            self.preview_rod(curve.get("rod"))
            return
        i = max(1, min(len(curve["t"]) - 1, np.searchsorted(curve["t"], t)))
        velocity = [curve[k][i] - curve[k][i - 1] for k in ("x", "y", "h")]
        self.show_state(t, phase, t - when, velocity=velocity)

    def telemetry(self, tr, stale):
        if not tr.rows or stale:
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
        )
