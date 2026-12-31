"""Docked HR705 position editor and read-only data sources."""
import csv
from pathlib import Path
import numpy as np
from PySide6.QtCore import Qt, QSignalBlocker
from PySide6.QtWidgets import (QCheckBox,QComboBox,QDoubleSpinBox,QFileDialog,
    QGridLayout,QHBoxLayout,QPushButton,QScrollArea,QSlider,QVBoxLayout,QWidget)
from .engine import ROOT
from .epc import EpcFeed, GROUPS
from .epc_ui import EpcPanel
from .bridge_ui import BridgePanel
from .joint_settings import JointSettings
from .motion import checked as check_goal, euler,rotation,load_trajectory
from .widgets import label, panel


def number(lo,hi,unit,step=1):
    field = QDoubleSpinBox()
    field.setDecimals(3)
    field.setRange(lo,hi)
    field.setSingleStep(step)
    field.setSuffix(unit)
    field.setKeyboardTracking(False)
    field.setAlignment(Qt.AlignRight)
    field.setMinimumWidth(0)
    field.wheelEvent = lambda e:e.ignore()
    return field


def scroller(content):
    scroll = QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    scroll.setWidget(content)
    return scroll


class PoseEditor(QWidget):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        layout = QVBoxLayout(self)
        layout.setContentsMargins(3,2,3,2)
        layout.setSpacing(6)
        row = QHBoxLayout()
        layout.addLayout(row)
        self.side = QComboBox()
        self.side.addItems(["右臂 · 组 1","左臂 · 组 2","躯干 · 组 0","头部 · 组 3"])
        self.mode = QComboBox()
        self.mode.addItems(["关节角度","末端位姿","关节限位"])
        row.addWidget(self.side,1)
        row.addWidget(self.mode,1)
        self.sheet, stack = panel(False,1,4,"")
        self.grid = QGridLayout()
        self.grid.setHorizontalSpacing(6)
        self.grid.setVerticalSpacing(6)
        stack.addLayout(self.grid)
        self.headers = [label("","sub") for _ in range(4)]
        for c,header in enumerate(self.headers):
            self.grid.addWidget(header,0,c)
        self.tags,self.boxes,self.sliders,self.values = [],[],[],[]
        self.lows,self.highs = [],[]
        for i in range(7):
            tag,actual = label(""),label("","actual")
            actual.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            spin = number(-360,360," °")
            spin.setFixedWidth(110)
            slider = QSlider(Qt.Horizontal)
            slider.setFocusPolicy(Qt.NoFocus)
            slider.wheelEvent = lambda e:e.ignore()
            low,high = number(-360,360,""),number(-360,360,"")
            for col,items in enumerate(((tag,), (slider,low), (spin,high), (actual,))):
                for item in items:
                    self.grid.addWidget(item,i+1,col)
            self.tags.append(tag)
            self.boxes.append(spin)
            self.sliders.append(slider)
            self.values.append(actual)
            self.lows.append(low)
            self.highs.append(high)
            spin.valueChanged.connect(lambda v,k=i:self.typed(k,v))
            slider.valueChanged.connect(lambda v,k=i:self.dragged(k,v))
        self.grid.setColumnStretch(1,1)
        self.lock = QCheckBox("约束末端姿态（RPY）")
        self.lock.setChecked(True)
        self.lock.toggled.connect(self.lock_changed)
        stack.addWidget(self.lock)
        self.follow_row,follow = panel(False,0,4,"")
        self.follow_text=label("","sub")
        self.follow_text.setWordWrap(True)
        follow.addWidget(self.follow_text)
        self.resume_btn=QPushButton("恢复本组跟随")
        self.resume_btn.clicked.connect(self.resume_follow)
        links=QHBoxLayout()
        links.addWidget(self.resume_btn)
        # A placeholder, intentionally not wired to any transport.
        self.send_real_btn=QPushButton("真机发送 · 未启用")
        self.send_real_btn.setToolTip("待现场核对 HR705 关节指令协议。所有调姿只控制仿真。")
        self.send_real_btn.setEnabled(False)
        links.addWidget(self.send_real_btn)
        follow.addLayout(links)
        self.follow_row.hide()
        self.hint = label("","sub")
        self.hint.setWordWrap(True)
        stack.addWidget(self.hint)
        stack.addStretch()
        self.scroll = scroller(self.sheet)
        layout.addWidget(self.scroll,1)
        self.transition,form = panel(True,0,5,"")
        self.live = QCheckBox("拖动即运动")
        self.live.setChecked(True)
        self.duration = number(.1,30," s",.1)
        self.duration.setDecimals(2)
        self.duration.setValue(1.5)
        self.duration.setFixedWidth(87)
        form.addWidget(self.live)
        form.addStretch()
        form.addWidget(label("过渡时长","sub"))
        form.addWidget(self.duration)
        layout.addWidget(self.transition)
        layout.addWidget(self.follow_row)
        self.message = label("","value")
        self.message.setWordWrap(True)
        self.message.hide()
        layout.addWidget(self.message)
        actions = QHBoxLayout()
        layout.addLayout(actions)
        self.read_btn = QPushButton("读取当前")
        self.read_btn.clicked.connect(self.read_action)
        actions.addWidget(self.read_btn)
        self.move_btn = QPushButton("执行运动")
        self.move_btn.setObjectName("primary")
        self.move_btn.clicked.connect(self.execute)
        actions.addWidget(self.move_btn)
        self.side.currentIndexChanged.connect(self.read)
        self.mode.currentIndexChanged.connect(self.read)
        self.dirty = False

    def bind(self):
        self.settings = JointSettings(self.win.sim,self.win.cfg.get("joint_settings",ROOT/"config/joint_settings.json"))
        with QSignalBlocker(self.side), QSignalBlocker(self.mode):
            self.side.setCurrentIndex(0)
            self.mode.setCurrentIndex(0)
        self.read()
        if self.settings.error:
            self.notify(self.settings.error,True)

    def notify(self,text="",alarm=False):
        self.message.setText(text)
        self.message.setVisible(bool(text))
        if text:
            self.win.log(text,alarm)

    def lock_changed(self,on):
        for i in range(3,6):
            for item in (self.boxes[i], self.sliders[i]):
                item.setEnabled(not self.cart or on)

    def current(self):
        if self.cart:
            pos,R = self.arm.pose()
            return np.r_[pos*1000,euler(R)]
        return np.degrees(self.win.sim.data.qpos[self.q])

    def read(self, *args, measured=False):
        s = self.win.sim
        if not s or not s.hr:
            return
        side = self.side.currentIndex()
        self.mode.model().item(1).setEnabled(side<2)
        if side>=2 and self.mode.currentIndex()==1:
            with QSignalBlocker(self.mode):
                self.mode.setCurrentIndex(0)
        self.cart = self.mode.currentIndex()==1
        self.editing = self.mode.currentIndex()==2
        self.notify()
        self.grid.setColumnStretch(2,int(self.editing))
        self.dirty = measured
        self.arm = s.motion.arms["RL"[side]] if side<2 else None
        if self.arm:
            self.ids,self.q = self.arm.act,self.arm.q
        else:
            names = GROUPS[0 if side==2 else 3]
            self.ids = np.array([s.model.actuator(k).id for k in names])
            self.q = s.model.jnt_qposadr[s.model.actuator_trnid[self.ids,0]]
        self.names = [s.model.actuator(int(i)).name for i in self.ids]
        self.lock.setVisible(self.cart)
        self.transition.setVisible(not self.editing)
        self.read_btn.setText("恢复本组默认" if self.editing else "读取当前")
        self.move_btn.setText("保存本组设置" if self.editing else "执行运动")
        titles = (("关节","下限 °","上限 °","当前值") if self.editing else
                  ("轴","目标滑块","目标值","当前值"))
        for widget,text in zip(self.headers,titles):
            widget.setText(text)
        self.hint.setText("限位只约束仿真目标。保存后暂停运动，悬停可查看模型范围。" if self.editing else
                          "基座坐标系 · J7 原点 · XYZ 为毫米，RPY 为度" if self.cart else
                          "滑块与目标值同步，可在「关节限位」调整范围。")
        self.initial_limits = {}
        vals = self.current()
        for i,spin in enumerate(self.boxes):
            show = i<len(vals)
            self.tags[i].setVisible(show)
            self.values[i].setVisible(show)
            for item in (spin,self.sliders[i]):
                item.setVisible(show and not self.editing)
            for item in (self.lows[i],self.highs[i]):
                item.setVisible(show and self.editing)
            if not show:
                continue
            act = self.ids[i]
            name = self.names[i]
            self.tags[i].setText(("X","Y","Z","Rx","Ry","Rz")[i] if self.cart else name.split("_")[0])
            mm = self.cart and i<3
            bounds = np.degrees(s.model.actuator_ctrlrange[act])
            lo,hi = ((-2000,2000) if mm else (-360,360)) if self.cart else bounds
            self.tags[i].setToolTip(name if not self.cart else self.tags[i].text())
            if self.editing:
                a,b = np.degrees(self.settings.defaults[act])
                for field,v in zip((self.lows[i],self.highs[i]),bounds):
                    field.setRange(np.ceil(a*1000-1e-8)/1000,np.floor(b*1000+1e-8)/1000)
                    field.setValue(v)
                    field.setToolTip(f"模型范围 {a:.3f}° 至 {b:.3f}°")
                self.initial_limits[name] = (self.lows[i].value(),self.highs[i].value())
            with QSignalBlocker(spin),QSignalBlocker(self.sliders[i]):
                spin.setSuffix(" mm" if mm else " °")
                spin.setRange(np.ceil(lo*1000-1e-8)/1000,np.floor(hi*1000+1e-8)/1000)
                spin.setSingleStep(10 if mm else 1)
                spin.setValue(vals[i])
                slider = self.sliders[i]
                slider.setRange(round(spin.minimum()*1000),round(spin.maximum()*1000))
                slider.setPageStep(10000 if mm else 1000)
                slider.setValue(round(spin.value()*1000))
                slider.setToolTip(f"{spin.minimum():g} 至 {spin.maximum():g}{spin.suffix()}")
        self.lock_changed(self.lock.isChecked())
        self.scroll.verticalScrollBar().setValue(0)
        self.sync()
        self.update_follow()

    @property
    def axis_group(self):
        return (1,2,0,3)[self.side.currentIndex()]

    def update_follow(self):
        feed=self.win.feed
        active=isinstance(feed,EpcFeed) and not self.editing
        self.follow_row.setVisible(active)
        if not self.editing:
            self.move_btn.setText("执行仿真运动" if active else "执行运动")
        if not active:
            return
        g=self.axis_group
        local=g in feed.local
        self.resume_btn.setEnabled(local)
        src="离线模拟" if feed.reader.sample else "EPC 只读"
        status=("本组由仿真控制" if local else "本组跟随中" if g in feed.groups else "本组未订阅")
        self.follow_text.setText(f"{src} · {status}")

    def resume_follow(self):
        feed=self.win.feed
        if not isinstance(feed,EpcFeed) or self.axis_group not in feed.local:
            return
        try:
            feed.resume(self.axis_group)
        except OSError as exc:
            self.win.pause()
            self.notify(str(exc),True)
            return
        self.read()
        self.win.log(self.side.currentText()+" 已恢复跟随")

    def read_action(self):
        if self.editing:
            self.save(True)
        else:
            self.read(measured=True)

    def sync(self):
        s = self.win.sim
        values = self.current()
        targets = values if self.cart else np.degrees(s.target[self.ids])
        for i,value in enumerate(values):
            self.values[i].setText(f"{value:.2f}"+("" if self.cart and i<3 else "°"))
            b,slider = self.boxes[i],self.sliders[i]
            if not self.editing and not self.dirty and not b.hasFocus() and not slider.isSliderDown():
                with QSignalBlocker(b),QSignalBlocker(slider):
                    b.setValue(targets[i])
                    slider.setValue(round(b.value()*1000))

    def typed(self,i,value):
        self.dirty = True
        with QSignalBlocker(self.sliders[i]):
            self.sliders[i].setValue(round(value*1000))

    def dragged(self,i,value):
        self.dirty = True
        with QSignalBlocker(self.boxes[i]):
            self.boxes[i].setValue(value/1000)
        if self.live.isChecked():
            self.execute(live_index=i)

    def save(self,restore=False):
        changes = {}
        for i,name in enumerate(self.names):
            lo,hi = self.lows[i].value(),self.highs[i].value()
            if not restore and lo>=hi:
                self.notify(f"{name.split('_')[0]} 下限须小于上限",True)
                return
            if restore:
                changes[name] = None
            elif (lo,hi)!=self.initial_limits[name]:
                # Preserve the exact model bound on an untouched side.
                old = np.degrees(self.win.sim.model.actuator_ctrlrange[self.ids[i]])
                changes[name] = [float(prev) if v==original else v
                                 for v,original,prev in zip((lo,hi),self.initial_limits[name],old)]
        try:
            self.settings.save(changes)
        except (ValueError,OSError,TypeError,OverflowError) as exc:
            self.notify(str(exc),True)
            return
        self.win.pause()
        self.win.manual()
        self.win.build_rows()
        self.read()
        self.notify(self.side.currentText()+(" 已恢复默认" if restore else " 设置已保存"))

    def execute(self,checked=False,*,live_index=None):
        if self.editing:
            self.save()
            return
        win,s = self.win,self.win.sim
        x = np.array([b.value() for b in self.boxes])
        try:
            if self.cart:
                goal = self.arm.solve(x[:3]/1000,rotation(x[3:6]) if self.lock.isChecked() else None)
            else:
                goal = np.radians(x[:len(self.ids)])
            goal=check_goal(s.model,self.ids,goal)
            win.manual_axes(self.ids)
            if live_index is None:
                s.motion.move(self.ids,goal,self.duration.value())
                self.dirty = False
            elif self.cart:
                s.target[self.ids] = goal
            else:
                s.target[self.ids[live_index]] = goal[live_index]
            win.group.setCurrentIndex(self.side.currentIndex())
            win.start()
            self.notify()
            if live_index is None:
                win.log(self.side.currentText()+" 位姿运动 · "+self.duration.text())
        except ValueError as exc:
            if self.message.text()!=str(exc):
                self.notify(str(exc),True)


class SourcePanel(QWidget):
    def __init__(self,win):
        super().__init__(win)
        self.win = win
        layout = QVBoxLayout(self)
        layout.setContentsMargins(3,2,3,2)
        self.channel = QComboBox()
        self.channel.addItems(["EPC 直连","UDP 实时接收","CSV 轨迹回放","EPC 双向仿真"])
        layout.addWidget(self.channel)
        content,col = panel(False,1,8,"")
        self.epc = EpcPanel(win)
        col.addWidget(self.epc)
        self.bridge = BridgePanel(win)
        col.addWidget(self.bridge)
        self.other,stack = panel(False,0,8,"")
        self.relative = QComboBox()
        self.relative.addItems(["绝对角度 · 需核对轴向和零位","相对首帧 · 预览变化"])
        stack.addWidget(self.relative)
        self.udp,udp = panel(False,0,8,"")
        cfg = win.cfg["feedback"]
        info = label(f"UDP  {cfg['bind']}:{cfg['port']}    来源  {cfg['sender']}","sub")
        info.setWordWrap(True)
        udp.addWidget(info)
        self.listen_btn = QPushButton("开始接收关节数据")
        self.listen_btn.clicked.connect(self.listen)
        udp.addWidget(self.listen_btn)
        stack.addWidget(self.udp)
        self.csv,csv = panel(False,0,8,"")
        self.even = QCheckBox("按等时间隔播放离散采样点")
        self.dt = number(.05,60," s",.1)
        self.dt.setValue(1.)
        self.dt.setEnabled(False)
        self.even.toggled.connect(self.dt.setEnabled)
        csv.addWidget(self.even)
        csv.addWidget(self.dt)
        self.csv_dir=ROOT/"config"
        self.open_csv_btn=QPushButton("打开关节 CSV 文件…")
        self.open_csv_btn.clicked.connect(self.open_csv)
        csv.addWidget(self.open_csv_btn)
        self.csv_summary=label("","sub")
        self.csv_summary.setWordWrap(True)
        csv.addWidget(self.csv_summary)
        self.run_csv_btn=QPushButton("运行 CSV 轨迹")
        self.run_csv_btn.setObjectName("primary")
        self.run_csv_btn.clicked.connect(self.replay)
        csv.addWidget(self.run_csv_btn)
        self.clear_csv()
        info = label("支持当前模型的 i-Sim 记录、time_s,joint,q_rad 或带时间戳的 *_rad 列。","sub")
        info.setWordWrap(True)
        csv.addWidget(info)
        stack.addWidget(self.csv)
        col.addWidget(self.other)
        self.msg = label("","value")
        self.msg.setWordWrap(True)
        self.msg.hide()
        col.addWidget(self.msg)
        col.addStretch()
        self.scroll = scroller(content)
        layout.addWidget(self.scroll)
        self.channel.currentIndexChanged.connect(self.select)
        self.select(0)

    def select(self,index):
        with QSignalBlocker(self.channel):
            self.channel.setCurrentIndex(index)
        if index and self.epc.reader:
            self.epc.disconnect()
        self.epc.setVisible(index==0)
        self.other.setVisible(index in (1,2))
        self.bridge.setVisible(index==3)
        self.udp.setVisible(index==1)
        self.csv.setVisible(index==2)
        self.msg.clear()
        self.msg.hide()
        self.scroll.verticalScrollBar().setValue(0)

    def connected(self,on):
        self.channel.setEnabled(not on)
        self.other.setEnabled(not on)
        self.win.end_feed.setVisible(on)
        self.bridge.connected(on)
        if not on:
            self.epc.disconnect()
        else:
            name = {"epc":"EPC 只读","epc_sample":"EPC 自测","bridge":"双向仿真"}.get(self.win.feed.session,"UDP 接收")
            self.win.end_feed.setText(name+"    ·    断开并暂停")

    def listen(self):
        try:
            self.win.listen(bool(self.relative.currentIndex()))
        except OSError as exc:
            self.msg.show()
            self.msg.setText(str(exc))

    def clear_csv(self):
        self.trajectory=None
        self.run_csv_btn.setEnabled(False)
        self.csv_summary.setText("尚未选择文件")
        self.csv_summary.setToolTip("")

    def csv_message(self,text,alarm=False):
        self.msg.setText(text)
        self.msg.show()
        self.win.log(text,alarm)

    def open_csv(self):
        path,_=QFileDialog.getOpenFileName(self,"打开关节 CSV 文件",str(self.csv_dir),"CSV (*.csv)")
        if not path:
            return
        path=Path(path)
        self.csv_dir=path.parent
        self.clear_csv()
        try:
            track=load_trajectory(path,self.win.sim)
        except (OSError,ValueError,TypeError,OverflowError,csv.Error) as exc:
            self.csv_message(f"打开失败 · {exc}",True)
            return
        self.trajectory=track
        self.csv_summary.setText(f"{path.name}\n{track.source} · {len(track.ids)} 轴 · {len(track.times)} 帧 · 原时长 {track.times[-1]:.3f} s")
        self.csv_summary.setToolTip(str(path))
        self.run_csv_btn.setEnabled(True)
        self.msg.hide()
        self.win.log(f"已加载 CSV · {path.name} · 等待运行")

    def replay(self):
        win=self.win
        if self.trajectory is None or win.feed:
            return
        if win.sim.collision and win.sim.collision.pending:
            self.csv_message("请先确认仿真碰撞，再运行 CSV 轨迹",True)
            return
        relative=bool(self.relative.currentIndex())
        interval=self.dt.value() if self.even.isChecked() else None
        try:
            data=self.trajectory.prepare(win.sim,relative,interval)
        except ValueError as exc:
            self.csv_message(f"未运行 · {exc}",True)
            return
        win.manual()
        win.pose.dirty=False
        win.sim.motion.replay(*data)
        win.start()
        self.csv_message(f"已启动 CSV 轨迹 · {'相对' if relative else '绝对'} · {len(data[1])} 帧")
