"""Read-only exterior illustration. Nothing here is used by the simulator."""
import math
import re

import numpy as np
from PySide6.QtCore import Qt, QPointF, QRectF, QTimer
from PySide6.QtGui import (QColor,QPainter,QPen,QPolygonF,QLinearGradient,
                           QRadialGradient,QFont)
from PySide6.QtWidgets import QWidget


def _value(text, fallback=0.):
    try:
        v = float(text)
        return v if math.isfinite(v) and abs(v)<10000 else fallback
    except (ValueError,TypeError):
        return fallback


def _paint(node, default):
    for key in ('appearance/paint','color'):
        c = node.find(key)
        if c is not None and all(x in c.attrib for x in ('red','green','blue')):
            return tuple(min(255,max(0,int(_value(c.get(k))))) for k in ('red','green','blue'))
    return default


def silhouette(root):
    """Only outer surfaces of the inline stack, normalized to a unit canvas."""
    nodes = [e for e in root.findall('rocket/subcomponents/stage/subcomponents/*')
             if e.tag in ('nosecone','bodytube','transition')][:80]
    scale = sum(max(0,_value(e.findtext('length'))) for e in nodes)
    if scale < 1e-8:
        return [],[]
    shell, fins = [],[]
    offset = 0.
    previous = next((_value(e.findtext('radius'))/scale for e in nodes
                     if _value(e.findtext('radius'))>0),.03)
    for part in nodes:
        size = max(0,_value(part.findtext('length')))/scale
        if not size:
            continue
        nose = part.tag=='nosecone'
        radius = _value(part.findtext('radius'),previous*scale)/scale
        aft = _value(part.findtext('aftradius'),radius*scale)/scale
        front = _value(part.findtext('foreradius'),radius*scale)/scale
        if not (0<=aft<=1 and 0<=front<=1):
            return [],[]
        color = _paint(part, (44,201,189) if nose else (208,223,236))
        profile = [(0,front),(1,aft)]
        if nose:
            # Smooth decorative taper for curved exterior profiles.
            profile = [(u,aft*(u if part.findtext('shape')=='conical' else u*(2-u)))
                       for u in np.linspace(0,1,24)]
        shell.append(([(.5-offset-size*u,r) for u,r in profile],color))
        for group in part.findall('subcomponents/*'):
            if len(fins)>=80:
                break
            if group.tag=='freeformfinset':
                shape=[(_value(v.get('x')),_value(v.get('y'))) for v in
                       group.findall('finpoints/point')[:256]]
            elif group.tag=='trapezoidfinset':
                a,b,c,h = [_value(group.findtext(k)) for k in
                          ('rootchord','tipchord','sweeplength','height')]
                shape=[(0,0),(c,h),(c+b,h),(a,0)]
            else:
                continue
            if len(shape)<3 or max(abs(v) for xy in shape for v in xy)>scale*2:
                continue
            start = _value(group.findtext('position'))/scale
            if group.find('position') is not None and group.find('position').get('type')=='bottom':
                start += size-shape[-1][0]/scale
            if abs(start)>2:
                continue
            count = min(16,max(1,int(_value(group.findtext('fincount'),1))))
            angle = math.radians(_value(group.findtext('rotation')))
            for j in range(count):
                az = angle+j*math.tau/count
                d = np.array([0,math.cos(az),math.sin(az)])
                pts = np.array([[.5-offset-start-x/scale,0,0]+(aft+y/scale)*d
                                for x,y in shape])
                fins.append((pts,d,_paint(group,(50,193,187) if j%2==0 else (66,108,149))))
        previous = aft
        offset += size
    return shell,fins


def rotation(axis, degrees):
    a = math.radians(degrees)
    c,s = math.cos(a),math.sin(a)
    matrix = np.eye(3)
    u,v = (axis+1)%3,(axis+2)%3
    matrix[u,u]=matrix[v,v]=c
    matrix[u,v],matrix[v,u]=-s,s
    return matrix


def attitude_channels(channels):
    result = {}
    for key,values in channels.items():
        match = re.fullmatch(r'(roll|pitch|yaw)(?:[_ ](?:angle|raw))?\s*(?:[\[(](°|deg|degrees?|rad|radians?)[\])])?', key.strip(),re.I)
        if match:
            axis,unit = match.groups()
            result.setdefault(axis.lower(),np.degrees(values) if (unit or '').lower().startswith('rad') else values)
    return result


class Exterior(QWidget):
    def __init__(self):
        super().__init__()
        self.shell,self.fins = [],[]
        self.setMinimumSize(260,155)
        self.setCursor(Qt.OpenHandCursor)
        self.angles = (0,0,0)
        self.spin = QTimer(self)
        self.spin.timeout.connect(self.turn)
        self.reset()

    def reset(self):
        self.roll,self.tilt,self.depth,self.zoom = 28.,-18.,-16.,1.
        self.update()

    def turn(self):
        self.roll=(self.roll+1.2)%360
        self.update()

    def mousePressEvent(self,e):
        self.origin=e.position()
        self.base=self.roll,self.tilt,self.depth

    def mouseMoveEvent(self,e):
        if e.buttons() and hasattr(self,'origin'):
            d=e.position()-self.origin
            self.depth=self.base[2]+d.x()*.5
            self.tilt=self.base[1]+d.y()*.45
            self.update()

    def mouseDoubleClickEvent(self,e):
        self.reset()

    def wheelEvent(self,e):
        self.zoom=max(.35,min(5,self.zoom*(1.14 if e.angleDelta().y()>0 else 1/1.14)))
        self.update()

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w,h=self.width(),self.height()
        center=QPointF(w/2,h/2)
        bg=QRadialGradient(center,max(w,h)*.65)
        bg.setColorAt(0,QColor('#1a3546'))
        bg.setColorAt(1,QColor('#07131f'))
        p.fillRect(self.rect(),bg)
        p.setPen(QPen(QColor('#243f50'),1))
        for r in (.31,.42):
            p.drawEllipse(center,h*r,h*r)
        p.setPen(QColor('#92b3c9'))
        p.setFont(QFont('Segoe UI',9))
        if not self.shell:
            p.drawText(self.rect(),Qt.AlignCenter,'Open a project with a supported exterior to preview it.')
            p.end()
            return
        p.drawText(14,22,'EXTERIOR     /     PREVIEW')
        p.drawText(QRectF(0,5,w-14,24),Qt.AlignRight|Qt.AlignVCenter,f'{self.zoom:.2f}×')
        p.drawText(14,h-12,'Drag to orbit     ·     Wheel to zoom     ·     Double-click to reset')
        roll,pitch,yaw=self.angles
        m=(rotation(2,self.tilt) @ rotation(1,self.depth) @ rotation(0,self.roll)
           @ rotation(1,yaw) @ rotation(2,-pitch) @ rotation(0,roll))
        axis=m[:,0]
        # Fit the projected outline, including off-axis vertices, inside the text margins.
        radius = max(r for profile,_ in self.shell for _,r in profile)
        bound = .5*np.abs(axis[:2])+radius*np.sqrt(np.maximum(0.,1-axis[:2]**2))
        for vertices,_,_ in self.fins:
            bound=np.maximum(bound,np.abs(vertices@m[:2].T).max(axis=0))
        scale=min((w-50)*.48/max(.05,bound[0]),(h-66)*.47/max(.05,bound[1]),w)*self.zoom
        p.translate(center)
        def point(xy):
            return QPointF(float(xy[0]*scale),float(xy[1]*scale))
        def tint(rgb,k):
            return QColor(*(min(255,max(0,int(c*k))) for c in rgb))
        def paint_fins(front):
            for vertices,direction,rgb in self.fins:
                normal=m@direction
                if bool(normal[2]>=0)!=front:
                    continue
                xy=vertices @ m.T
                grad=QLinearGradient(point(xy[0]),point(xy[len(xy)//2]))
                grad.setColorAt(0,tint(rgb,.53))
                grad.setColorAt(1,tint(rgb,1.1-.23*normal[1]))
                p.setBrush(grad)
                p.setPen(QPen(tint(rgb,1.2),.75))
                p.drawPolygon(QPolygonF([point(v) for v in xy]))
        paint_fins(False)
        # Orthographic silhouette of a stack of circular sections.
        d=axis[:2]
        mag=np.linalg.norm(d)
        perp=np.array([-d[1],d[0]])/mag if mag>1e-6 else np.array([0,1])
        along=d/mag if mag>1e-6 else np.array([1,0])
        for profile,rgb in (self.shell[::-1] if axis[2]>0 else self.shell):
            high,low=[],[]
            for x,r in profile:
                high.append(point(d*x+perp*r))
                low.append(point(d*x-perp*r))
            radius=max(r for _,r in profile)
            grad=QLinearGradient(point(-perp*radius),point(perp*radius))
            for u,k in [(0,.5),(.12,.94),(.27,1.18),(.52,.93),(.87,.48),(1,.68)]:
                grad.setColorAt(u,tint(rgb,k))
            p.setBrush(grad)
            p.setPen(Qt.NoPen)
            p.drawPolygon(QPolygonF(high+low[::-1]))
            for x,r in (profile[0],profile[-1]):
                if r:
                    loop=[point(d*x+perp*r*math.sin(a)+along*r*axis[2]*math.cos(a))
                          for a in np.linspace(0,math.tau,48)]
                    p.drawPolygon(QPolygonF(loop))
            if profile[-1][0]<-.499 and axis[2]<0 and profile[-1][1]>0:
                p.setBrush(tint(rgb,.42))
                p.drawPolygon(QPolygonF(loop))
        paint_fins(True)
        p.end()
