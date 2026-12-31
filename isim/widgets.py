from collections import deque
import math
import numpy as np

import mujoco as mj
from PySide6.QtCore import Signal, Qt, QPointF, QRectF, QSize
from PySide6.QtGui import QColor, QIcon, QImage, QPainter, QPainterPath, QPen, QPixmap, QLinearGradient
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget)


PATHS = {
    "stop":"M5 5H19V19H5Z",
    "video":"M3 5H15V19H3ZM15 10L21 6V18L15 14",
    "replay":"M3 10a9 9 0 1 1 2 8M3 4v6h6M10 8l6 4-6 4Z",
    "alert":"M12 3L22 20H2ZM12 9v5M12 17v.2",
    "compare":"M3 19V5M3 19H21M6 14l5-6 4 4 6-7M6 17l6-4 4 3 5-4",
    "bolt":"M14 2L4 14h7l-1 8 10-13h-7Z",
    "mark": "M12 2 22 7.5v9L12 22 2 16.5v-9L12 2M2 7.5l10 5.8L22 7.5M12 13.3V22M7 5l10 5.5v5",
    "play": "M6 4 20 12 6 20Z", "pause":"M7 5v14M17 5v14",
    "step":"M5 5 16 12 5 19ZM20 5V19",
    "reset":"M3 11a9 9 0 1 1 2 7M3 4v7h7",
    "folder":"M2 6V4h8l3 3h8v3M2 6v13h17l3-9H5L2 19",
    "camera":"M3 7h5l2-3h4l2 3h5v13H3ZM16 13a4 4 0 1 1-8 0 4 4 0 1 1 8 0",
    "record":"M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0",
    "fit":"M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5M15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0",
    "wave":"M2 12h5l3-9 4 18 3-9h5",
    "list":"M3 5h2M9 5h12M3 12h2M9 12h12M3 19h2M9 19h12",
    "layers":"M2 7 12 2l10 5-10 5L2 7M2 12l10 5 10-5M2 17l10 5 10-5",
    "sliders":"M3 6h4m4 0h10M3 12h11m4 0h3M3 18h4m4 0h10M7 4h4v4H7ZM14 10h4v4h-4ZM7 16h4v4H7Z",
    "help":"M22 12a10 10 0 1 1-20 0 10 10 0 1 1 20 0M9 9a3 3 0 1 1 5 2.3Q12 13 12 14M12 17v.2",
    "spark":"M12 2l2.7 7.3L22 12l-7.3 2.7L12 22l-2.7-7.3L2 12l7.3-2.7Z"
}


def icon(name, color="#b7cbde"):
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path d="{PATHS[name]}" stroke="{color}" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" fill="none"/></svg>'
    pix = QPixmap(64, 64)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    QSvgRenderer(svg.encode()).render(p)
    p.end()
    return QIcon(pix)


def button(title, glyph, fn, tip="", kind=""):
    btn = QPushButton(title)
    btn.setIcon(icon(glyph, "#06262e" if kind == "primary" else "#b7cbde"))
    btn.setIconSize(QSize(17,17))
    btn.setToolTip(tip or title)
    btn.setObjectName(kind)
    btn.clicked.connect(fn)
    return btn


def panel(horizontal=False, margin=12, spacing=8, name="panel"):
    widget = QFrame()
    widget.setObjectName(name)
    box = (QHBoxLayout if horizontal else QVBoxLayout)(widget)
    box.setContentsMargins(*([margin]*4))
    box.setSpacing(spacing)
    return widget, box


def label(text, role=""):
    widget = QLabel(text)
    widget.setTextFormat(Qt.PlainText)
    widget.setObjectName(role)
    return widget


def heading(text, symbol):
    bar, box = panel(True, 0, 8, "")
    glyph = QLabel()
    glyph.setPixmap(icon(symbol, "#4cdece").pixmap(19,19))
    box.addWidget(glyph)
    box.addWidget(label(text, "title"))
    box.addStretch()
    return bar


class Canvas(QWidget):
    wristMoved = Signal(str,object,object)
    objectSelected = Signal(int)
    objectMoved = Signal(object)
    objectReleased = Signal()

    def __init__(self):
        super().__init__()
        self.view = None
        self.image = QImage()
        self.pos0 = None
        self.drag = None
        self.handles = True
        self.object_drag = self.selected_uid = None
        self.dirty = True
        self.setMinimumSize(320,240)
        self.setCursor(Qt.OpenHandCursor)

    def refresh(self):
        if not self.view:
            return
        rgb = self.view.render(self.width(), self.height())
        h, w, _ = rgb.shape
        self.image = QImage(rgb.data, w, h, 3*w, QImage.Format_RGB888).copy()
        self.dirty = False
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#172638"))
        if not self.image.isNull():
            p.drawImage(self.rect(), self.image)
        if self.view:
            cam = self.view.sim.cam
            a, e = math.radians(cam.azimuth), math.radians(cam.elevation)
            origin = QPointF(self.width()-53, self.height()-54)
            p.setRenderHint(QPainter.Antialiasing)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(8,16,28,125))
            p.drawEllipse(origin,42,42)
            for x,y,c,t in [(math.sin(a),math.sin(e)*math.cos(a),"#ff8593","X"),
                            (-math.cos(a),math.sin(e)*math.sin(a),"#72dfab","Y"),
                            (0,-math.cos(e),"#75baff","Z")]:
                p.setPen(QPen(QColor(c),2))
                p.drawLine(origin,origin+QPointF(23*x,23*y))
                p.drawText(origin+QPointF(32*x-4,32*y+4),t)
            self.paint_axes(p)
            for side,(point,*_) in self.wrists().items():
                color = QColor("#61ffe3" if side=="R" else "#ffbf70")
                p.setBrush(QColor(5,21,33,162))
                p.setPen(QPen(color,2))
                p.drawEllipse(point,12,12)
                p.drawText(QRectF(point.x()-11,point.y()-11,22,22),Qt.AlignCenter,"右" if side=="R" else "左")
            if self.drag:
                p.setPen(QPen(QColor("#edfbff"),1,Qt.DashLine))
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(self.drag[-1],16,16)
        p.end()

    def project(self,position):
        # Perspective projection in logical Qt pixels.
        c,other=self.view.scene.camera
        delta=position-(c.pos+other.pos)*.5
        depth=float(delta@c.forward)
        if depth<=c.frustum_near or not c.frustum_near:
            return None
        scale=depth*(c.frustum_top-c.frustum_bottom)/c.frustum_near/self.height()
        right=np.cross(c.forward,c.up)
        xy=QPointF(self.width()/2+delta@right/scale,self.height()/2-delta@c.up/scale)
        return xy,position,right*scale,c.up.copy()*scale,c.forward.copy()*scale

    def wrists(self):
        if not self.view or not self.view.sim.hr or not self.handles:
            return {}
        out={}
        for side,arm in self.view.sim.motion.arms.items():
            info=self.project(arm.pose()[0])
            if info:
                out[side]=info
        return out

    def axes(self):
        s=self.view.sim
        if not s.workcell or self.selected_uid not in s.workcell.ids:
            return []
        pos=s.data.mocap_pos[s.workcell.ids[self.selected_uid]]
        info=self.project(pos)
        if not info:
            return []
        center,_,right,up,_=info
        scale=float(np.linalg.norm(up))
        axes=[]
        for i in range(3):
            direction=np.array([right[i],-up[i]])/scale
            length=np.linalg.norm(direction)
            if length<.12:
                continue
            unit=direction/length
            tip=center+QPointF(*unit)*(47+18*length)
            axes.append((i,center,tip,unit,scale/length))
        return axes

    def paint_axes(self,p):
        for i,center,tip,unit,_ in self.axes():
            color=QColor(("#ff8593","#72dfab","#75baff")[i])
            p.setPen(QPen(QColor("#061524"),4))
            p.drawLine(center,tip)
            p.setPen(QPen(color,2))
            p.drawLine(center,tip)
            p.setBrush(QColor("#091624"))
            p.drawEllipse(tip,9,9)
            p.drawText(QRectF(tip.x()-9,tip.y()-10,18,20),Qt.AlignCenter,"XYZ"[i])

    def pick_object(self,point):
        if not self.view or not self.view.sim.workcell:
            return None
        sim=self.view.sim
        for axis in self.axes():
            if (axis[2]-point).manhattanLength()<=14:
                return self.selected_uid,axis
        geom,flex,skin=(np.full(1,-1,np.int32) for _ in range(3))
        mj.mjv_select(sim.model,sim.data,sim.opt,self.width()/self.height(),
                      point.x()/self.width(),1-point.y()/self.height(),self.view.scene,
                      np.zeros(3),geom,flex,skin)
        uid=sim.workcell.pick.get(int(geom[0]))
        return (uid,None) if uid is not None else None

    def cancel_object_drag(self):
        if self.object_drag is not None:
            self.object_drag=None
            self.objectReleased.emit()
            self.pos0=None

    def resizeEvent(self, event):
        self.dirty = True

    def mousePressEvent(self, event):
        self.pos0 = event.position()
        if event.button()==Qt.LeftButton:
            picked=self.pick_object(event.position())
            if picked:
                uid,axis=picked
                sim=self.view.sim
                info=self.project(sim.data.mocap_pos[sim.workcell.ids[uid]].copy())
                if info:
                    self.object_drag=(info,axis)
                    self.objectSelected.emit(uid)
                    self.setCursor(Qt.SizeAllCursor)
                    return
            for side,(center,p,right,up,depth) in self.wrists().items():
                if (event.position()-center).manhattanLength()<21:
                    self.drag = (side,p,right,up,depth,event.position())
                    break
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.cancel_object_drag()
        self.pos0 = None
        self.drag = None
        self.update()
        self.setCursor(Qt.OpenHandCursor)

    def mouseMoveEvent(self, event):
        if self.pos0 is None or not self.view:
            return
        if self.object_drag:
            (_,p,right,up,depth),axis=self.object_drag
            dx,dy=(event.position()-self.pos0).toTuple()
            if axis:
                i,_,_,unit,factor=axis
                target=p.copy()
                target[i]+=np.dot([dx,dy],unit)*factor
            else:
                target=p+dy*depth if event.modifiers() & Qt.ShiftModifier else p+dx*right-dy*up
            if event.modifiers() & Qt.ControlModifier:
                if axis:
                    target[i]=round(target[i],2)
                else:
                    target=np.round(target,2)
            self.objectMoved.emit(target)
            return
        if self.drag:
            side,p,right,up,depth,_ = self.drag
            dx,dy = (event.position()-self.pos0).toTuple()
            target = p+dy*depth if event.modifiers() & Qt.ShiftModifier else p+dx*right-dy*up
            self.drag = side,p,right,up,depth,event.position()
            plane = None if event.modifiers() & Qt.ShiftModifier else np.array([right,up])/np.linalg.norm(up)
            self.wristMoved.emit(side,target,plane)
            self.update()
            return
        delta = (event.position()-self.pos0)/self.height()
        self.pos0 = event.position()
        move = mj.mjtMouse.mjMOUSE_ROTATE_V
        if event.buttons() & (Qt.RightButton | Qt.MiddleButton):
            move = mj.mjtMouse.mjMOUSE_MOVE_V
        s = self.view.sim
        mj.mjv_moveCamera(s.model, move, delta.x(), delta.y(), s.cam)
        self.dirty = True

    def wheelEvent(self, event):
        if self.view and not self.drag and not self.object_drag:
            s = self.view.sim
            mj.mjv_moveCamera(s.model, mj.mjtMouse.mjMOUSE_ZOOM, 0, -event.angleDelta().y()/1200, s.cam)
            self.dirty = True


class Trace(QWidget):
    """Last eight seconds of measured scalar joint position."""
    def __init__(self):
        super().__init__()
        self.points = deque(maxlen=2000)
        self.setMinimumHeight(78)

    def append(self, t, q):
        if self.points and t <= self.points[-1][0]:
            self.points.pop()
        self.points.append((t, q))
        while self.points[0][0] < t-8:
            self.points.popleft()
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        area = QRectF(65,11,self.width()-85,self.height()-34)
        if not self.points:
            p.setPen(QColor("#95aabe"))
            p.drawText(self.rect(), Qt.AlignCenter, "此模型没有可绘制的单轴关节")
            p.end()
            return
        values = [q for _,q in self.points]
        lo, hi = min(values), max(values)
        pad = max(.1,(hi-lo)*.15)
        lo, hi = lo-pad, hi+pad
        t0 = max(self.points[-1][0]-8, 0)
        for i in range(3):
            y = area.top()+area.height()*i/2
            p.setPen(QColor("#283849"))
            p.drawLine(QPointF(area.left(),y),QPointF(area.right(),y))
            p.setPen(QColor("#92a8ba"))
            p.drawText(QRectF(0,y-10,57,20),Qt.AlignRight | Qt.AlignVCenter,f"{hi-(hi-lo)*i/2:.2f}")
        for i in range(5):
            x = area.left()+area.width()*i/4
            p.setPen(QColor("#263848"))
            p.drawLine(QPointF(x,area.top()),QPointF(x,area.bottom()))
            p.setPen(QColor("#92a8ba"))
            p.drawText(QRectF(x-24,area.bottom()+2,48,20),Qt.AlignCenter,f"{t0+2*i:.1f}s")
        path = QPainterPath()
        for i,(t,q) in enumerate(self.points):
            pos = QPointF(area.left()+(t-t0)*area.width()/8,area.bottom()-(q-lo)*area.height()/(hi-lo))
            (path.lineTo if i else path.moveTo)(pos)
        p.setPen(QPen(QColor("#4ce0c7"),2))
        p.drawPath(path)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#55e8ce"))
        p.drawEllipse(pos,3,3)
        path.lineTo(pos.x(),area.bottom())
        path.lineTo(area.left(),area.bottom())
        grad = QLinearGradient(0,area.top(),0,area.bottom())
        grad.setColorAt(0,QColor(62,236,206,65))
        grad.setColorAt(1,QColor(62,236,206,0))
        p.fillPath(path,grad)
        p.end()
