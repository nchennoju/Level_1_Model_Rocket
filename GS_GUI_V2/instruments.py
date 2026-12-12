"""Attitude model and flight instruments for the Qt console."""
import math
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QPointF, QRectF, Signal
from PySide6.QtGui import QColor, QPainter, QPolygonF, QFont, QPen, QPainterPath, QRadialGradient, QLinearGradient
from PySide6.QtWidgets import QWidget, QVBoxLayout, QHBoxLayout, QLabel, QComboBox, QPushButton

from telemetry import CHANNELS

CYAN = '#52e5cf'
PINK = '#ff78c6'
GOLD = '#ffd35a'
BG = '#101d2c'


def pretty(v, digits=1):
    return f'{v:,.{digits}f}' if math.isfinite(v) else '—'


class Trace(QWidget):
    remove = Signal(object)
    changed = Signal()
    def __init__(self, key):
        super().__init__()
        box = QVBoxLayout(self)
        box.setContentsMargins(0,0,0,0)
        bar = QHBoxLayout()
        self.combo = QComboBox()
        for name, (label, unit) in CHANNELS.items():
            self.combo.addItem(label+'  /  '+unit, name)
        self.combo.setCurrentIndex(self.combo.findData(key))
        self.combo.currentIndexChanged.connect(lambda: self.changed.emit())
        self.value = QLabel()
        self.value.setObjectName('number')
        bar.addWidget(self.combo)
        bar.addStretch()
        bar.addWidget(self.value)
        close = QPushButton('−')
        close.setToolTip('Remove chart')
        close.clicked.connect(lambda: self.remove.emit(self))
        close.setFixedWidth(30)
        bar.addWidget(close)
        box.addLayout(bar)
        self.graph = pg.PlotWidget(background=BG)
        self.graph.setMinimumSize(160,65)
        self.graph.showGrid(x=True,y=True,alpha=.23)
        self.graph.hideButtons()
        self.graph.setMenuEnabled(False)
        self.graph.setMouseEnabled(x=False,y=False)
        self.graph.getAxis('bottom').setLabel('Time', units='s')
        self.path = self.graph.plot(pen=pg.mkPen(CYAN,width=2))
        self.base = self.graph.plot(pen=pg.mkPen(GOLD,width=1.7,style=Qt.DashLine))
        self.fit = self.graph.plot(pen=pg.mkPen(PINK,width=2))
        box.addWidget(self.graph)

    def refresh(self, rows, seconds, limits, yellow, pink):
        key = self.combo.currentData()
        y = [getattr(row,key) for row in rows]
        self.value.setText(pretty(y[-1],5 if key in ('lat','lon') else 1) if y else '—')
        self.path.setData(seconds,y,connect='finite')
        self.graph.setXRange(*limits,padding=0)
        for line, points in ((self.base,yellow),(self.fit,pink)):
            if key == 'alt_m' and points:
                line.setData([p[0] for p in points],[p[3] for p in points])
            else:
                line.clear()


class Attitude(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(230,270)
        self.angles = None
        self.demo_time = None
        self.phase = ""
        self.orbit, self.elevation = 22., 18.
        self.mesh = self._model_mesh()
        self.setCursor(Qt.OpenHandCursor)
        self.setToolTip('Drag to orbit · Double-click to reset')

    def mousePressEvent(self, e):
        self.origin = e.position()
        self.start = self.orbit,self.elevation

    def mouseMoveEvent(self, e):
        if e.buttons() and hasattr(self, 'origin'):
            diff = e.position()-self.origin
            self.orbit = self.start[0]+diff.x()*.65
            self.elevation = max(-82,min(82,self.start[1]+diff.y()*.55))
            self.update()

    def mouseDoubleClickEvent(self, e):
        self.orbit,self.elevation=22.,18.
        self.update()

    def paintEvent(self, event):
        qp = QPainter(self)
        qp.setRenderHint(QPainter.Antialiasing)
        qp.fillRect(self.rect(),QColor(BG))
        if not self.angles or not all(map(math.isfinite,self.angles)):
            qp.setPen(QColor('#9cb3c7'))
            qp.drawText(self.rect(),Qt.AlignCenter,'Waiting for attitude')
        else:
            self.draw(qp,*self.angles)
        qp.end()

    @staticmethod
    def _flame(qp, transform, cx, cy, size, t):
        # Project a layered, flickering sprite along the current view of the mesh.
        dx,dy = -transform[:2,0]
        extent = math.hypot(dx,dy)
        qp.save()
        qp.translate(cx+.86*dx*size,cy+.86*dy*size)
        qp.rotate(math.degrees(math.atan2(dy,dx)))
        qp.scale(size,size)
        glow = QRadialGradient(QPointF(.13*extent,0),.34)
        glow.setColorAt(0,QColor(255,186,54,192))
        glow.setColorAt(1,QColor(255,94,8,0))
        qp.setPen(Qt.NoPen)
        qp.setBrush(glow)
        qp.drawEllipse(QPointF(.13*extent,0),.34,.34)
        flicker = .59+.075*math.sin(31*t)+.045*math.sin(49*t)
        for factor,width,color in ((1,.098,'#ff5821'),(.77,.078,'#ffa526'),(.48,.056,'#fff4bc')):
            length = max(.04,factor*flicker*extent)
            bend = .035*factor*math.sin(27*t+factor)
            path = QPainterPath(QPointF(-.015,-width))
            path.cubicTo(length*.42,-width*1.4,length*.68,bend-width*.32,length,bend)
            path.cubicTo(length*.61,bend+width*.43,length*.33,width*1.5,-.015,width)
            path.closeSubpath()
            qp.fillPath(path,QColor(color))
        qp.restore()

    @staticmethod
    def _canopy(qp, transform, cx, cy, size, h, w, elapsed, opening, az):
        # Draw the illustrative canopy in the upper part of the attitude display.
        if opening <= 0:
            return
        qp.save()
        attach = QPointF(cx+size*transform[0,0]*.12,cy+size*transform[1,0]*.12)
        radius = min(w*.30,h*.27)*(.13+.87*opening)
        sway = math.sin(elapsed*1.8)*math.cos(az)
        x = cx+radius*.16*sway
        y = cy+(h*.32-cy)*opening
        qp.setPen(QPen(QColor(209,231,245,190),1))
        for f in (-1,-.74,-.4,0,.4,.74,1):
            qp.drawLine(attach,QPointF(x+radius*f,y+radius*.09*(1-f*f)))
        qp.translate(x,y)
        # Seven bowed panels with curved seams, alternating fabric and highlights.
        for i in range(7):
            u,v = -1+2*i/7, -1+2*(i+1)/7
            path = QPainterPath(QPointF(0,-radius*.75))
            path.cubicTo(radius*.72*u,-radius*.75,radius*u,-radius*.34,
                         radius*u,radius*.09*(1-u*u))
            path.quadTo(radius*(u+v)/2,radius*(.02-.09*((u+v)/2)**2),
                        radius*v,radius*.09*(1-v*v))
            path.cubicTo(radius*v,-radius*.34,radius*.72*v,-radius*.75,0,-radius*.75)
            gradient=QLinearGradient(0,-radius*.75,0,radius*.12)
            colors = ('#ffc268','#ff5d2b','#aa2824') if i%2==0 else ('#ffffff','#e6effb','#91a8c2')
            for pos,col in zip((0,.56,1),colors):
                gradient.setColorAt(pos,QColor(col))
            qp.setPen(QPen(QColor(46,42,47,115),.8))
            qp.setBrush(gradient)
            qp.drawPath(path)
        qp.restore()

    def draw(self, qp, roll, pitch, yaw):
        w, h = self.width(), self.height()*.58
        cx, cy = w/2, h/2
        size = min(w*.40, (h-22)*.46)
        # Use the playback clock, including on pause, reverse seeks and frame skips.
        t = self.demo_time
        opening = 0.
        if t is not None:
            if self.phase=='PARACHUTE':
                u = min(1.,max(0.,(t-12.)/.95))
                opening = u*u*(3-2*u)
            if self.phase in ('PRELAUNCH','BOOST'):
                cy = (h-22)*.42
                size = min(w*.29,(h-22)*.345)
            elif self.phase=='COAST':
                settle = min(1.,max(0.,(t-4.)/.55))
                cy = (h-22)*.42*(1-settle) + cy*settle
                size = min(w*.29,(h-22)*.345)*(1-settle)+size*settle
            elif self.phase=='PARACHUTE':
                cy += h*.18*opening
                size = size*(1-opening)+min(w*.32,h*.205)*opening
        qp.save()
        qp.setClipRect(QRectF(0,0,w,h-19))
        r, p, y, az, el = np.radians([roll,pitch,yaw,self.orbit,self.elevation])
        co, si = math.cos, math.sin
        # East, north, up. Positive pitch lifts the nose, yaw is clockwise from north.
        forward = np.array([si(y)*co(p), co(y)*co(p), si(p)])
        left = np.array([-co(y), si(y), 0])
        up = np.cross(forward, left)
        body = np.column_stack((forward, left*co(r)+up*si(r), up*co(r)-left*si(r)))
        camera = np.array([[co(az),si(az),0],
                           [si(az)*si(el),-co(az)*si(el),-co(el)],
                           [si(az)*co(el),-co(az)*co(el),si(el)]])

        qp.setPen(QPen(QColor('#30485e'),1))
        for radius in (.55,1.):
            qp.drawEllipse(QPointF(cx,cy),size*radius,size*radius*abs(si(el)))
        qp.setFont(QFont('Segoe UI',9))
        for i, letter in enumerate('NESW'):
            a = i*math.pi/2
            dx,dy,_ = camera @ [si(a),co(a),0]
            qp.setPen(QColor('#97acbf'))
            qp.drawText(QRectF(cx+size*dx-10,cy+size*dy-10,20,20),Qt.AlignCenter,letter)
        transform = camera @ body
        if t is not None and self.phase=='BOOST':
            self._flame(qp,transform,cx,cy,size,t)
        if opening:
            self._canopy(qp,transform,cx,cy,size,h,w,t-12,opening,az)
        surfaces = []
        for vertices, base in self.mesh:
            xyz = np.asarray(vertices) @ transform.T
            normal = np.cross(xyz[1]-xyz[0], xyz[2]-xyz[0])
            normal /= max(1e-9, np.linalg.norm(normal))
            if normal[2] < 0:
                normal *= -1
            light = .55 + .52 * max(0, normal @ [-.35,-.72,.6])
            color = '#%02x%02x%02x' % tuple(min(255, int(c*light)) for c in base)
            xy = xyz[:,:2] * size + [cx,cy]
            surfaces.append((xyz[:,2].mean(),xy.ravel().tolist(),color))
        for _,xy,color in sorted(surfaces,key=lambda item:item[0]):

            qp.setBrush(QColor(color))
            qp.setPen(QPen(QColor(color),1))
            qp.drawPolygon(QPolygonF([QPointF(x,y) for x,y in zip(xy[::2],xy[1::2])]))
        qp.restore()
        qp.setPen(QColor('#8ca8be'))
        qp.drawText(QRectF(0,h-19,w,18),Qt.AlignCenter,'DRAG TO ORBIT')
        hh = self.height()-h-14
        qp.save()
        qp.setClipRect(QRectF(0,h+10,w,hh))
        qp.translate(cx,h+10+hh/2)
        qp.rotate(-roll)
        qp.translate(0, min(90,max(-90,pitch))*hh/180)
        qp.fillRect(QRectF(-w,-2*hh-w,2*w,2*hh+w),QColor('#326999'))
        qp.fillRect(QRectF(-w,0,2*w,2*hh+w),QColor('#765443'))
        qp.setPen(QPen(QColor('#e7f4ff'),2))
        qp.drawLine(-w,0,w,0)
        for i in range(-90,91,15):
            if i:
                z = -i*hh/180
                qp.drawLine(QPointF(-24,z),QPointF(24,z))
                qp.drawText(QPointF(32,z+4),str(i))
        qp.restore()
        qp.translate(cx,h+10+hh/2)
        qp.setPen(QPen(QColor(GOLD),3))
        qp.setBrush(Qt.NoBrush)
        qp.drawEllipse(QPointF(0,0),5,5)
        for direction in (-1,1):
            qp.drawLine(12*direction,0,54*direction,0)

    @staticmethod
    def _model_mesh():
        # Decorative display mesh in normalized coordinates, local +X forward.
        faces = []
        steel, orange, ink = (205, 225, 242), (255, 120, 45), (46, 84, 116)
        count = 16
        def ring(x, radius):
            return [(x, radius*math.cos(a), radius*math.sin(a))
                    for a in np.arange(count)*math.tau/count]
        previous = ring(-.86, .105)
        faces.append((previous, ink))
        for x, radius, color in [(-.73,.125,ink), (-.58,.125,orange),
                                 (.28,.125,steel), (.36,.125,ink),
                                 (.56,.125,steel), (.78,.09,orange), (1.,0.,orange)]:
            current = ring(x, radius)
            for j in range(count):
                face = [previous[j-1], previous[j], current[j], current[j-1]]
                faces.append((face, ink if j == 1 and color == steel else color))
            previous = current
        for i in range(4):
            a = i*math.pi/2
            face = [(x,r*math.cos(a),r*math.sin(a)) for x,r in
                    [(-.8,.105),(-.89,.31),(-.73,.31),(-.43,.11)]]
            faces.append((face, orange if i == 1 else ink))
        return faces


