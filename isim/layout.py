"""Desktop workbench layout. Actions are bound to the owning Window."""
from PySide6.QtCore import Qt, QSize
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import (
    QButtonGroup, QComboBox, QLabel, QLineEdit, QMenuBar, QPlainTextEdit, QScrollArea,
    QSplitter, QStackedWidget, QTreeWidget, QTreeWidgetItem, QSizePolicy
)
from .engine import ROOT
from .pose_ui import PoseEditor, SourcePanel
from .scene_ui import SceneEditor
from .widgets import Canvas, Trace, button, heading, icon, label, panel

TABS = [("运行日志","list"),("关节曲线","wave"),("力矩曲线","bolt"),
        ("虚实对比","compare"),("报警信息","alert")]


class Layout:
    def build_interface(self):
        main, stack = panel(False,6,5,"base")
        self.setCentralWidget(main)
        stack.addWidget(self.header())
        stack.addWidget(self.toolbar())
        split = QSplitter(Qt.Vertical)
        split.setChildrenCollapsible(False)
        body = QSplitter(Qt.Horizontal)
        body.setChildrenCollapsible(False)
        body.addWidget(self.library())
        body.addWidget(self.center())
        body.addWidget(self.inspector())
        body.setSizes([220,840,366])
        body.setStretchFactor(1,1)
        split.addWidget(body)
        split.addWidget(self.console())
        split.setSizes([620,148])
        split.setStretchFactor(0,4)
        split.setStretchFactor(1,1)
        stack.addWidget(split,1)
        footer, line = panel(True,0,12,"")
        line.addWidget(label("  ●  本地仿真", "value"))
        self.status = label("", "sub")
        self.status.setMinimumWidth(1)
        self.status.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        line.addWidget(self.status,1)
        self.stat = label("", "sub")
        line.addWidget(self.stat)
        stack.addWidget(footer)
        self.build_menus()

    def header(self):
        top,row = panel(True,5,8,"top")
        logo = QLabel()
        logo.setPixmap(icon("mark","#4ce0c7").pixmap(28,28))
        row.addSpacing(5)
        row.addWidget(logo)
        row.addWidget(label("i-Sim", "mark"))
        row.addSpacing(10)
        self.menus = QMenuBar()
        self.menus.setNativeMenuBar(False)
        row.addWidget(self.menus,1)
        row.addWidget(label("智能机器人仿真平台  ","sub"))
        return top

    def build_menus(self):
        def menu(title, actions):
            group = self.menus.addMenu(title)
            for text, fn in actions:
                action = group.addAction(text)
                action.triggered.connect(lambda checked=False, f=fn:f())
            return group
        menu("文件",[("打开模型…    Ctrl+O",self.open_model),("视口截图",self.capture),
                     ("录像回放…",self.replay),("打开输出目录",self.show_output),("退出",self.close)])
        menu("编辑",[("搜索资源",self.search.setFocus),("恢复初始控制量",self.restore_controls),
                     ("清空运行日志",self.logs.clear),("清空报警信息",self.alarms.clear)])
        menu("仿真",[("启动 / 暂停    Space",self.toggle),("停止",self.stop),
                     ("复位    Backspace",self.reset),("单步    Ctrl+→",self.single_step),
                     ("开启 / 结束录像",self.video_btn.click),("开启 / 结束 CSV 记录",self.record.click)])
        scenes = menu("场景",[("场景搭建 · HR705",lambda:self.show_section("scene")),
                              ("装配工作台示例",lambda:self.builder.open_file(ROOT/"models/hr705/装配工作台.json")),
                              ("打开工位场景…",self.builder.open_dialog),("展开全部",self.tree.expandAll),("折叠全部",self.tree.collapseAll)])
        scenes.addSeparator()
        for spec in self.cfg["scenes"]:
            scenes.addAction(spec["name"]).triggered.connect(lambda checked=False, s=spec:self.load(s))
        menu("机器人",[("i-Robot EPC 小脑…",self.epc_dialog),("位姿控制…",self.edit_pose),("拖动手腕开关",self.hand_btn.click),
                        ("小脑 V3.0 数据…",self.source_dialog),("关节状态",lambda:self.show_status(0)),
                        ("执行器控制",lambda:self.show_status(1)),
                        ("HR705 动作演示",self.robot_demo),("模型信息",self.model_info)])
        menu("传感器",[("传感器读数",self.sensors),("相机与连接状态",self.connections_info),
                       ("显示接触点",self.toggle_contacts)])
        menu("数据分析",[(name,lambda n=i:self.change_tab(n)) for i,(name,_) in enumerate(TABS)]
             + [("载入实测 CSV…",self.import_data)])
        menu("设置",[("刷新帧率…",self.set_fps),("选择输出目录…",self.set_output),
                     ("还原视角    F",self.camera_home),("打开配置目录",self.show_config)])
        menu("帮助",[("操作帮助",self.help),("使用说明",self.show_readme),("关于 i-Sim",self.about)])

    def toolbar(self):
        bar,row = panel(True,6,5,"top")
        self.play = button("启动","play",self.start,"启动或继续仿真","primary")
        self.pause_btn = button("暂停","pause",self.pause)
        self.stop_btn = button("停止","stop",self.stop,"保持末帧，结束演示、记录和录像")
        self.step = button("单步","step",self.single_step,"推进一个物理步")
        self.speed = QComboBox()
        self.speed.addItems(["0.25×","0.5×","1×","2×"])
        self.speed.setCurrentIndex(2)
        self.speed.setToolTip("目标仿真倍率")
        for btn in [self.play,self.pause_btn,self.stop_btn,
                    button("复位","reset",self.reset),self.step,self.speed]:
            row.addWidget(btn)
        row.addSpacing(7)
        self.video_btn = button("录像","video",self.video_clicked,"录制 MP4 视口画面","record")
        self.video_btn.setCheckable(True)
        self.record = button("记录","record",self.record_clicked,"保存 CSV 轨迹","record")
        self.record.setCheckable(True)
        row.addWidget(self.video_btn)
        row.addWidget(button("回放","replay",self.replay,"打开 MP4 录像"))
        row.addWidget(self.record)
        row.addWidget(button("截图","camera",self.capture,"保存视口 PNG"))
        row.addStretch()
        self.demo = button("动作演示","spark",self.toggle_demo,"切换双臂周期动作")
        self.demo.setCheckable(True)
        row.addWidget(self.demo)
        row.addWidget(button("","folder",self.show_output,"打开输出目录","flat"))
        return bar

    def library(self):
        left, col = panel(False,10,8)
        left.setMinimumWidth(188)
        col.addWidget(heading("场景资源库","layers"))
        self.search = QLineEdit()
        self.search.setPlaceholderText("搜索模型、工位或类别")
        self.search.setClearButtonEnabled(True)
        self.search.textChanged.connect(self.filter)
        col.addWidget(self.search)
        self.tree = QTreeWidget()
        self.tree.setHeaderHidden(True)
        self.tree.setIndentation(15)
        self.tree.setIconSize(QSize(25,20))
        self.tree.setExpandsOnDoubleClick(False)
        self.tree.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.tree.setVerticalScrollMode(QTreeWidget.ScrollPerPixel)
        self.items = {}
        groups = {}
        for name in ["机器人","工业场景","模型库","工装","物料","官方示例"]:
            parent = groups["模型库"] if name in ("工装","物料") else self.tree
            item = QTreeWidgetItem(parent,[name])
            item.setIcon(0,icon("folder","#64cfc1"))
            item.setExpanded(name in ("机器人","工业场景","模型库"))
            groups[name] = item
        for spec in self.cfg["scenes"]:
            item = QTreeWidgetItem(groups.get(spec.get("group"),groups["官方示例"]),[spec["name"]])
            item.setData(0,Qt.UserRole,spec)
            item.setToolTip(0,spec["category"]+"  ·  "+spec["file"])
            preview = ROOT/"models/previews"/(spec["id"]+".png")
            item.setIcon(0,QIcon(str(preview)) if preview.exists() else icon("mark"))
            self.items[spec["id"]] = item
        self.tree.itemClicked.connect(self.choose)
        self.tree.itemActivated.connect(self.choose)
        col.addWidget(self.tree,1)
        col.addWidget(button("打开本地模型","folder",self.open_model,"支持 XML、MJCF、URDF"))
        return left

    def center(self):
        viewport, inner = panel(False,0,0)
        bar,row = panel(True,5,8,"")
        self.name = label("", "title")
        self.state = label("已暂停","status")
        self.time = label("0.000 s","value")
        self.name.setMinimumWidth(1)
        row.addSpacing(6)
        row.addWidget(self.name)
        row.addWidget(self.state)
        row.addStretch()
        self.hand_btn = button("拖动","fit",lambda checked:self.set_handles(checked),"拖动腕部圆点，Shift 拖动调整深度")
        self.hand_btn.setCheckable(True)
        self.hand_btn.setChecked(True)
        row.addWidget(self.hand_btn)
        row.addWidget(self.time)
        row.addWidget(button("","fit",self.camera_home,"还原视角  ·  F","flat"))
        inner.addWidget(bar)
        self.canvas = Canvas()
        self.canvas.wristMoved.connect(self.move_wrist)
        inner.addWidget(self.canvas,1)
        tips,row = panel(True,6,8,"")
        self.mouse_hint = label("左键旋转    右键平移    滚轮缩放","sub")
        self.mouse_hint.setMinimumWidth(0)
        row.addWidget(self.mouse_hint)
        row.addStretch()
        self.contact = label("", "sub")
        row.addWidget(self.contact)
        inner.addWidget(tips)
        return viewport

    def inspector(self):
        side,col = panel(False,8,6)
        side.setMinimumWidth(332)
        side.setObjectName("inspector")
        status,items = panel(False,2,6,"")
        bar,row = panel(True,0,5,"")
        self.mode = QComboBox()
        self.mode.addItems(["关节状态","执行器控制"])
        self.mode.currentIndexChanged.connect(self.build_rows)
        self.group = QComboBox()
        self.group.addItems(["右臂","左臂","躯干","头部","底盘","全部"])
        self.group.currentIndexChanged.connect(self.build_rows)
        row.addWidget(self.mode,3)
        row.addWidget(self.group,2)
        items.addWidget(bar)
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        items.addWidget(self.scroll,1)
        block, rows = panel(False,7,3,"card")
        self.connections = []
        for key, val in [("小脑连接","未接入"),("ROS 2 连接","未接入"),("相机状态","未接入"),("实时倍率","0.00×")]:
            item, row = panel(True,0,3,"")
            row.addWidget(label(key,"sub"))
            row.addStretch()
            data = label(val,"value" if key=="实时倍率" else "sub")
            row.addWidget(data)
            rows.addWidget(item)
            self.connections.append(data)
        items.addWidget(block)
        self.note = label("", "note")
        self.note.setWordWrap(True)
        items.addWidget(self.note)
        self.pose = PoseEditor(self)
        self.source = SourcePanel(self)
        self.builder = SceneEditor(self)
        self.canvas.objectSelected.connect(self.builder.begin_drag)
        self.canvas.objectMoved.connect(self.builder.drag_to)
        self.canvas.objectReleased.connect(self.builder.finish_drag)
        self.sections = {}
        for key,title,glyph,content in [("status","机器人状态","list",status),
                                        ("pose","位姿控制","sliders",self.pose),
                                        ("source","小脑 V3.0","wave",self.source),
                                        ("scene","场景搭建","layers",self.builder)]:
            bar = button(title,glyph,lambda on,k=key:self.show_section(k if on else None),kind="fold")
            bar.setCheckable(True)
            bar.setMinimumHeight(36)
            bar.setToolTip("展开或收起"+title)
            col.addWidget(bar)
            col.addWidget(content,1)
            content.hide()
            self.sections[key] = (bar,content)
        self.fold_space = QLabel()
        col.addWidget(self.fold_space,1)
        self.ack_hit = button("确认碰撞","alert",self.ack_collision)
        self.ack_hit.setObjectName("collision")
        self.ack_hit.hide()
        col.addWidget(self.ack_hit)
        self.end_feed = button("断开接收","stop",self.pause)
        self.end_feed.hide()
        col.addWidget(self.end_feed)
        return side

    def show_section(self, key):
        if key=="scene" and not self.builder.active():
            if self.feed:
                self.sections["scene"][0].setChecked(False)
                self.log("请先断开当前接收，再切换到 HR705 碰撞联调场景",True)
                return
            spec=next(s for s in self.cfg["scenes"] if s["id"]=="hr705_epc")
            if not self.load(spec):
                return
        for name,(bar,content) in self.sections.items():
            bar.setChecked(name==key)
            content.setVisible(name==key)
        self.fold_space.setVisible(key is None)
        if key=="scene":
            self.builder.sync()
        else:
            self.canvas.selected_uid=None
            self.canvas.update()
        if key=="pose":
            self.pose.sync()
        if key!="source" and self.source.epc.reader:
            self.source.epc.disconnect()

    def show_status(self,index):
        self.mode.setCurrentIndex(index)
        self.show_section("status")

    def console(self):
        bottom, inner = panel(False,6,4)
        bar, row = panel(True,0,5,"")
        self.tabs = QButtonGroup(self)
        self.pages = QStackedWidget()
        self.trace = Trace()
        self.torque = Trace()
        self.logs = QPlainTextEdit()
        self.alarms = QPlainTextEdit()
        self.alarms.setPlaceholderText("当前无报警")
        for field in (self.logs,self.alarms):
            field.setReadOnly(True)
            field.setMaximumBlockCount(500)
        compare, box = panel(False,6,6,"card")
        self.comparison = label("","value")
        self.comparison.setWordWrap(True)
        line, controls = panel(True,0,8,"")
        controls.addWidget(button("载入实测 CSV","folder",self.import_data))
        controls.addWidget(label("实测列  time_s / joint / q_rad      按当前旋转关节和仿真时间对齐","sub"),1)
        box.addWidget(line)
        box.addWidget(self.comparison,1)
        for i,(name,glyph) in enumerate(TABS):
            btn = button(name,glyph,lambda checked,n=i:self.change_tab(n),kind="tab")
            btn.setCheckable(True)
            self.tabs.addButton(btn,i)
            row.addWidget(btn)
        for page in (self.logs,self.trace,self.torque,compare,self.alarms):
            self.pages.addWidget(page)
        row.addStretch()
        self.live = label("","value")
        row.addWidget(self.live)
        self.signal = QComboBox()
        self.signal.setMaximumWidth(180)
        self.signal.currentIndexChanged.connect(self.change_joint)
        row.addWidget(self.signal)
        inner.addWidget(bar)
        inner.addWidget(self.pages,1)
        self.change_tab(0)
        return bottom
