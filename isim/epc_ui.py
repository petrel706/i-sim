"""Read-only i-Robot EPC preview and simulation source selection."""
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (QComboBox,QWidget,QGridLayout,QHBoxLayout,QLineEdit,QPlainTextEdit,
                               QPushButton,QVBoxLayout)

from .epc import Reader, EpcFeed, QUERIES
from .widgets import panel
from .widgets import label


class EpcPanel(QWidget):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.reader = self.last = None
        box = QVBoxLayout(self)
        box.setContentsMargins(0,0,0,0)
        box.setSpacing(5)
        cfg = win.cfg["epc"]
        address = QGridLayout()
        box.addLayout(address)
        self.ip = QLineEdit(cfg["ip"])
        self.port = QLineEdit(str(cfg["port"]))
        self.port.setMaximumWidth(85)
        self.unit = QComboBox()
        self.unit.addItem("度 °","deg")
        self.unit.addItem("弧度 rad","rad")
        self.unit.setCurrentIndex(self.unit.findData(cfg["unit"]))
        for i,(title,field) in enumerate((("EPC 地址",self.ip),("TCP 端口",self.port),("回包单位",self.unit))):
            address.addWidget(label(title,"sub"),0,i)
            address.addWidget(field,1,i)
        address.setColumnStretch(0,1)
        self.ip.setMinimumWidth(96)
        self.port.setFixedWidth(74)
        row = QHBoxLayout()
        box.addLayout(row)
        self.group = QComboBox()
        for text,groups in [("双臂  ·  1 + 2",(1,2)),("右臂  ·  1",(1,)),("左臂  ·  2",(2,)),
                            ("躯干或单组监视  ·  0",(0,)),("头部  ·  3",(3,)),
                            ("全身  ·  0 + 1 + 2 + 3",(0,1,2,3))]:
            self.group.addItem(text,groups)
        self.live = QPushButton("连接并读取")
        self.live.clicked.connect(lambda:self.connect_reader(False))
        self.sample = QPushButton("离线自测")
        self.sample.clicked.connect(lambda:self.connect_reader(True))
        self.stop = QPushButton("断开")
        self.stop.clicked.connect(self.disconnect)
        self.stop.setEnabled(False)
        row.addWidget(label("轴组"))
        row.addWidget(self.group,1)
        row = QHBoxLayout()
        box.addLayout(row)
        for btn in (self.live,self.sample,self.stop):
            row.addWidget(btn)
        self.state = label("未连接  ·  点击离线自测可使用模拟数据","value")
        self.state.setWordWrap(True)
        box.addWidget(self.state)
        self.details = QPlainTextEdit()
        self.details.setReadOnly(True)
        self.details.setFixedHeight(108)
        self.details.setPlaceholderText("连接后显示固件版本、机型、使能、模式、倍率、工具和工件号、原始关节与位姿数据。")
        box.addWidget(self.details,1)
        optional,aux = panel(False,1,5,"")
        self.queries = QPushButton("更多查询   ·   IO / 寄存器 / 队列")
        self.queries.setCheckable(True)
        self.queries.toggled.connect(optional.setVisible)
        optional.hide()
        query = QHBoxLayout()
        aux.addLayout(query)
        self.query = QComboBox()
        for method,(_,_,title,_) in QUERIES.items():
            self.query.addItem(title,method)
        self.query_group = QComboBox()
        self.query_key = QLineEdit()
        self.query_button = QPushButton("查询一次")
        self.query_button.setEnabled(False)
        self.query_button.clicked.connect(self.request)
        self.query_result = label("连接后可按需查询 IO、寄存器和队列状态。","sub")
        self.query_result.setWordWrap(True)
        self.query_result.setMaximumHeight(46)
        query.addWidget(label("按需查询","sub"))
        query.addWidget(self.query)
        query.addWidget(self.query_group)
        query = QHBoxLayout()
        aux.addLayout(query)
        query.addWidget(self.query_key,1)
        query.addWidget(self.query_button)
        aux.addWidget(self.query_result)
        self.query.currentIndexChanged.connect(self.query_changed)
        self.group.currentIndexChanged.connect(self.query_changed)
        self.query_changed()
        self.notice = label("只读连接。请先核对机型、轴组、方向和单位。","note")
        self.notice.setWordWrap(True)
        box.addWidget(self.notice)
        bottom = QHBoxLayout()
        box.addLayout(bottom)
        self.mode = QComboBox()
        self.mode.addItem("同步当前姿态 · 绝对角度",False)
        self.mode.addItem("相对首帧 · 仅预览变化",True)
        self.mode.currentIndexChanged.connect(lambda:self.update_preview())
        bottom.addWidget(self.mode,1)
        self.follow = QPushButton("开始仿真跟随")
        self.follow.setObjectName("primary")
        self.follow.setEnabled(False)
        self.follow.clicked.connect(self.apply_feed)
        box.addWidget(self.follow)
        box.addWidget(self.queries)
        box.addWidget(optional)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_preview)
        self.timer.start(100)


    def query_changed(self):
        method = self.query.currentData()
        self.query_group.clear()
        for group in self.group.currentData():
            self.query_group.addItem(f"组 {group}",group)
        self.query_group.setVisible(method in ("getUF","getUT"))
        limit = QUERIES[method][3]
        self.query_key.clear()
        self.query_key.setPlaceholderText("队列名称" if limit is None else f"索引 0–{limit}")

    def request(self):
        try:
            self.reader.request(self.query.currentData(),self.query_key.text(),self.query_group.currentData())
        except ValueError as exc:
            self.query_result.setText(str(exc))
            return
        self.query_button.setEnabled(False)
        self.query_result.setText("读取中…")

    def connect_reader(self,sample):
        if self.win.feed:
            return
        self.disconnect()
        cfg = self.win.cfg["epc"].copy()
        try:
            if not sample:
                cfg.update(ip=self.ip.text().strip(),port=int(self.port.text()),unit=self.unit.currentData())
            else:
                cfg.update(ip="127.0.0.1",port=25000,unit="deg")
            self.reader = Reader(cfg,self.group.currentData(),sample)
        except (ValueError,TypeError) as exc:
            self.state.setText(f"请核对地址、端口和采样设置 · {exc}")
            return
        if not sample:
            self.win.cfg["epc"].update(cfg)
        self.details.clear()
        self.state.setText("正在读取模拟数据…" if sample else f"正在连接 {cfg['ip']}…")
        self.notice.setText("等待第一帧，尚未驱动仿真。")
        self.reader.start()
        for w in (self.ip,self.port,self.unit,self.group,self.live,self.sample):
            w.setEnabled(False)
        self.stop.setEnabled(True)

    def disconnect(self):
        if self.reader:
            self.reader.close()
            self.reader = None
        self.last = None
        self.mode.setEnabled(True)
        self.queries.setEnabled(True)
        self.follow.setEnabled(False)
        self.stop.setEnabled(False)
        for w in (self.ip,self.port,self.unit,self.group,self.live,self.sample):
            w.setEnabled(True)
        self.query_button.setEnabled(False)
        self.query_result.setText("连接后可按需查询 IO、寄存器和队列状态。")
        self.query_result.setToolTip("")
        self.state.setText("未连接")
        self.notice.setText("只读连接。请先核对机型、轴组、方向和单位。")
        self.details.clear()

    def update_preview(self):
        following = isinstance(self.win.feed,EpcFeed)
        r = self.win.feed.reader if following else self.reader
        if not r or not self.isVisible():
            return
        try:
            snap = r.snapshot()
        except OSError as exc:
            if following:
                return
            self.disconnect()
            self.state.setText(str(exc))
            self.win.log(str(exc),True)
            return
        if snap is None:
            return
        if not following and self.last is None:
            self.query_button.setEnabled(True)
        if not following and not self.query_button.isEnabled() and r.result is not None:
            self.query_result.setText(r.result[:180])
            self.query_result.setToolTip(r.result)
            self.query_button.setEnabled(True)
        if self.last!=snap.timestamp:
            self.last = snap.timestamp
            source = "离线自测" if r.sample else "EPC 已连接"
            self.state.setText(f"{source} · {snap.sdk} · {snap.version}")
            lines = []
            unit = "°" if r.cfg["unit"]=="deg" else "rad"
            for g,values in snap.angles.items():
                row = {k:(v if v is not None else "—") for k,v in snap.info[g].items()}
                lines.append(f"组 {g}   {row['getGpRobotName']}    状态 {row['getGpState']}    "
                             f"使能 {row['getEn']}    模式 {row['getOpMode']}    倍率 {row['getRatio']}%")
                lines.append(f"工具 {row['getToolNum']}    工件 {row['getWorkNum']}    点动坐标系 {row['getJogCoord']}")
                lines.append(f"关节 ({unit})   "+"   ".join(f"{v:.3f}" for v in values))
                loc = snap.info[g]["getLocData"]
                lines.append("原始位姿    "+("   ".join(f"{v:.2f}" for v in loc) if loc else "—"))
                lines.append("")
            scroll = self.details.verticalScrollBar()
            pos = scroll.value()
            self.details.setPlainText("\n".join(lines).strip())
            scroll.setValue(pos)
        if following:
            local="、".join(str(g) for g in sorted(self.win.feed.local))
            self.notice.setText(("模拟反馈" if r.sample else "EPC 反馈")+
                                (" · 组 "+local+" 由仿真控制" if local else " · 正在跟随"))
            return
        try:
            EpcFeed(self.win.sim,r,self.mode.currentData())
        except (ValueError,OverflowError,OSError) as exc:
            self.follow.setEnabled(False)
            self.notice.setText(str(exc))
        else:
            self.follow.setEnabled(True)
            self.notice.setText("模拟数据，单位为度。自测不会访问网络。" if r.sample else
                                "仅同步选中轴组。先核对机型、单位、零位和轴向。调姿不发送给真机。")

    def apply_feed(self):
        if not self.reader or self.win.feed:
            return
        try:
            feed = EpcFeed(self.win.sim,self.reader,self.mode.currentData())
            self.win.start_epc(feed)
        except (ValueError,OverflowError,OSError) as exc:
            self.notice.setText(str(exc))
            self.win.log(f"跟随未启动 · {exc}",True)
            return
        # Keep the multi-group feedback viewer scrollable during a live session.
        self.queries.setChecked(False)
        for control in (self.queries,self.mode,self.follow,self.stop,self.query_button):
            control.setEnabled(False)
        self.reader = None  # Ownership transfers to Window until stop/reset/close.
        self.update_preview()
