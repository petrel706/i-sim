from datetime import datetime
from pathlib import Path
from time import monotonic

import mujoco as mj
from PySide6.QtCore import Qt, QTimer, QUrl
from PySide6.QtGui import QKeySequence, QShortcut, QDesktopServices
from PySide6.QtWidgets import QMainWindow, QFileDialog, QMessageBox, QSlider, QInputDialog

from .engine import ROOT, Simulation, View, Recorder, output_file
from .layout import Layout
from .feedback import Feedback
from .epc import EpcFeed
from .epc_bridge import Bridge
from .widgets import icon, label, panel
from .media import Video, Playback
from .compare import metrics, reference


class Window(QMainWindow, Layout):
    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.feed = None
        self.running = False
        self.video = self.rec = self.sim = self.measured = None
        self.rows = []
        self.setWindowTitle("i-Sim 智能机器人仿真平台")
        self.setWindowIcon(icon("mark","#4ce0c7"))
        self.resize(1440,900)
        self.setAcceptDrops(True)
        self.build_interface()
        self.alarms.setObjectName("alarms")
        self.logs.setPlaceholderText("等待仿真环境初始化")
        for key, fn in [("Space",self.toggle), ("Ctrl+O",self.open_model), ("Backspace",self.reset),
                        ("F",self.camera_home), ("Ctrl+Right",self.single_step)]:
            QShortcut(QKeySequence(key),self,activated=fn)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(round(1000/cfg["fps"]))
        self.log("仿真环境初始化完成")

    def set_handles(self,on):
        self.canvas.handles = on
        self.canvas.drag = None
        self.canvas.update()
        if self.sim.workcell:
            self.mouse_hint.setText("拖动物体    Shift 调深度    单击选中    空白旋转")
            return
        self.mouse_hint.setText("拖动腕部圆点    Shift + 拖动调整深度    空白旋转    滚轮缩放"
                                if on and self.sim.hr else "左键旋转    右键平移    滚轮缩放")

    def ensure_hr(self):
        if self.sim.hr:
            return True
        return self.load(next(s for s in self.cfg["scenes"] if s["id"]=="hr705"))

    def edit_pose(self):
        if self.ensure_hr():
            self.show_section("pose")

    def epc_dialog(self):
        if self.ensure_hr():
            if not self.feed:
                self.source.select(0)
            self.show_section("source")

    def start_epc(self, feed):
        feed.align()
        self.manual()
        self.feed = feed
        self.last_issue = None
        self.pose.dirty = False
        self.source.connected(True)
        src = "EPC 自测" if feed.reader.sample else "EPC 只读"
        self.connections[0].setText(src)
        side={(2,):1,(0,):2,(3,):3}.get(feed.reader.groups,0)
        self.group.setCurrentIndex(side)
        self.pose.side.setCurrentIndex(side)
        self.pose.read()
        self.refresh()
        self.set_running(True)
        mode = "相对首帧" if feed.relative else "首帧已同步 · 绝对角度"
        self.log(f"{src} · {feed.reader.latest.version} · 组 {feed.reader.groups} · {mode}")

    def source_dialog(self):
        if self.ensure_hr():
            self.show_section("source")

    def manual(self):
        self.disconnect_feed()
        self.sim.set_demo(False)
        self.demo.setChecked(False)
        if self.sim.motion:
            self.sim.motion.cancel()

    def manual_axes(self,ids):
        if isinstance(self.feed,EpcFeed):
            added=self.feed.take_over(ids)
            self.sim.motion.cancel()
            self.pose.update_follow()
            if added:
                self.log(f"轴组 {sorted(added)} 仅由仿真控制，其他轴组继续跟随")
        else:
            self.manual()

    def move_wrist(self,side,target,plane=None):
        s = self.sim
        arm = s.motion.arms[side]
        try:
            goal = arm.solve(target,seed=s.target[arm.act],plane=plane)
        except ValueError as exc:
            self.status.setText(str(exc))
            return
        self.manual_axes(arm.act)
        self.pose.dirty = False
        self.pose.side.setCurrentIndex(int(side=="L"))
        self.group.setCurrentIndex(int(side=="L"))
        s.target[arm.act] = goal
        self.start()
        target = arm.scratch.xpos[arm.body]
        self.status.setText(("右" if side=="R" else "左")+"腕目标  ·  "+
                            "  ".join(f"{k} {v*1000:.0f}" for k,v in zip("XYZ",target))+" mm")

    def listen(self, relative):
        feed = Feedback(self.sim,self.cfg["feedback"],relative)
        self.manual()
        self.feed = feed
        self.last_issue = None
        self.connections[0].setText("等待反馈")
        self.pose.dirty = False
        self.source.connected(True)
        self.start()
        self.log("只读监听已启动 · "+("相对首帧" if relative else "绝对角度"))

    def disconnect_feed(self):
        if self.feed is not None:
            self.sim.target[:] = self.sim.data.ctrl
            if isinstance(self.feed,EpcFeed):
                self.sim.motion.cancel()
            self.feed.close()
            self.feed = None
            self.pose.update_follow()
            self.connections[0].setText("未接入")
            self.connections[1].setText("未接入")
            self.source.connected(False)
            self.builder.controls()
            self.log("已断开实时接收")

    def poll_feed(self):
        feed = self.feed
        try:
            frame,issue = feed.receive()
        except OSError as exc:
            self.pause()
            self.log(str(exc),True)
            return
        if issue and issue!=self.last_issue:
            self.log("反馈帧已拒绝 · "+issue,True)
            self.last_issue = issue
        if frame is not None:
            ids,goal = frame
            self.sim.target[ids] = goal
            self.connections[0].setText({"sample":"测试流","ros2":"关节桥接","v3":"V3 数据流","epc":"EPC 只读","epc_sample":"EPC 自测"}[feed.session])
            self.connections[1].setText("只读转发" if feed.session=="ros2" else "未接入")
            self.last_issue = None
        elif feed.last is not None and monotonic()-feed.last>feed.cfg["timeout_s"]:
            self.pause()
            self.connections[0].setText("反馈超时")
            self.log("反馈超时，已暂停并断开，请重新开启接收",True)

    def build_rows(self):
        if not self.sim:
            return
        s = self.sim
        m = s.model
        contents, stack = panel(False,1,1,"")
        self.rows = []
        controls = self.mode.currentIndex()==1
        self.group.setVisible(s.hr)
        ids = list(range(m.nu)) if controls else s.joints
        if s.hr and controls:
            ids.sort(key=lambda i:not m.actuator(i).name.startswith("J"))
        for i in ids:
            name = (m.actuator(i).name or f"执行器 {i+1}") if controls else s.joint_name(i)
            short = name.replace("__Joint","").replace("_Joint","") if s.hr else name
            if s.hr:
                match = ("右臂" if short.endswith("_R") else "左臂" if short.endswith("_L")
                         else "躯干" if short.startswith(("W","L")) else "头部" if short.startswith("H") else "底盘")
                if self.group.currentText() not in ("全部", match):
                    continue
                if self.group.currentText() in ("右臂","左臂"):
                    short = short.split("_")[0]
            box, col = panel(False,4 if controls else 1,3,"card" if len(self.rows)%2==0 else "")
            title, line = panel(True,0,4,"")
            text = label(short)
            text.setToolTip(name)
            text.setMinimumWidth(0)
            line.addWidget(text,1)
            value = label("","value")
            line.addWidget(value)
            col.addWidget(title)
            slider = None
            if controls and m.actuator_ctrllimited[i]:
                slider = QSlider(Qt.Horizontal)
                slider.setRange(0,2000)
                slider.setFocusPolicy(Qt.NoFocus)
                slider.wheelEvent = lambda e:e.ignore()
                slider.valueChanged.connect(lambda v,k=i:self.set_control(k,v))
                col.addWidget(slider)
            elif controls:
                box.setToolTip("未定义有限控制范围，仅显示读数")
            self.rows.append((i,value,slider))
            stack.addWidget(box)
        if not self.rows:
            stack.addWidget(label("此分组暂无对应数据","sub"))
        stack.addStretch()
        self.scroll.setWidget(contents)
        self.update_rows()

    def update_rows(self):
        s = self.sim
        for i, value, slider in self.rows:
            if self.mode.currentIndex()==1:
                u = s.target[i]
                value.setText(f"{u*180/3.14159265:.1f}°" if s.hr else f"{u:.3f}")
                if slider and not slider.isSliderDown():
                    lo, hi = s.model.actuator_ctrlrange[i]
                    slider.blockSignals(True)
                    slider.setValue(round((u-lo)/(hi-lo)*2000))
                    slider.blockSignals(False)
            else:
                q,v,unit = s.joint_values(i)
                value.setText(f"{q:.2f}{unit}")
                value.setToolTip(f"速度  {v:.2f}{unit}/s")

    def set_control(self, i, val):
        self.manual_axes([i])
        lo, hi = self.sim.model.actuator_ctrlrange[i]
        self.pose.dirty = False
        self.sim.target[i] = lo + (hi-lo)*val/2000
        self.update_rows()
        if self.sim.hr:
            self.start()
        elif not self.running:
            self.status.setText("已更新控制目标，运行或单步后生效")

    def log(self, text, alarm=False):
        stamp = datetime.now().strftime("%H:%M:%S")
        entry = f"{stamp}    [{'报警' if alarm else '信息'}]    {text}"
        self.logs.appendPlainText(entry)
        if alarm:
            self.alarms.appendPlainText(entry)
        self.status.setText(text[:54])
        self.status.setToolTip(text)

    def error(self, title, exc):
        self.log(f"{title}  {exc}", True)
        QMessageBox.warning(self,title,str(exc)[:650])

    def filter(self, query):
        key = query.strip().lower()
        def matches(node, parent_match=False):
            spec = node.data(0,Qt.UserRole) or {}
            found = parent_match or key in (node.text(0)+spec.get("category","")).lower()
            children = [matches(node.child(i),found) for i in range(node.childCount())]
            visible = found or any(children)
            node.setHidden(not visible)
            if key and visible:
                node.setExpanded(True)
            return visible
        for i in range(self.tree.topLevelItemCount()):
            matches(self.tree.topLevelItem(i))

    def choose(self, item, column=0):
        spec = item.data(0,Qt.UserRole)
        if not spec:
            if self.tree.currentItem() is item:
                item.setExpanded(not item.isExpanded())
            return
        if not self.sim or spec != self.sim.spec:
            self.load(spec)

    def load(self, spec, *, layout=None, editing=False, keep_pose=False):
        if not editing:
            self.set_running(False)
        new_view = None
        try:
            s = Simulation(spec, self.builder.items if layout is None else layout)
            if editing and self.sim and self.sim.workcell:
                import copy
                s.cam=copy.copy(self.sim.cam)
                s.opt=copy.copy(self.sim.opt)
                if keep_pose:
                    for key in ("qpos","qvel","ctrl"):
                        getattr(s.data,key)[:]=getattr(self.sim.data,key)
                    s.target[:]=s.data.ctrl
                    s.data.time=self.sim.data.time
                    mj.mj_forward(s.model,s.data)
                    s.workcell.check(s.data)
            new_view = View(s, self.cfg)
            new_view.render(96,72)
        except Exception as exc:
            if new_view:
                new_view.close()
            self.select_current()
            if editing:
                self.builder.notify(str(exc))
            else:
                self.error("模型加载失败",exc)
            return False
        if editing:
            self.set_running(False)
        self.end_recordings()
        self.canvas.cancel_object_drag()
        if self.canvas.view:
            self.canvas.view.close()
        self.sim = s
        if s.workcell:
            self.builder.items=s.workcell.items
        self.ack_hit.hide()
        self.canvas.view = new_view
        self.select_current()
        self.source.epc.disconnect()
        self.source.clear_csv()
        self.source.msg.clear()
        self.source.msg.hide()
        for btn in [self.demo,self.hand_btn,self.sections["pose"][0],self.sections["source"][0]]:
            btn.setVisible(s.hr)
        self.set_handles(self.hand_btn.isChecked())
        self.demo.setChecked(False)
        self.note.setText("工位预演 · 工件按脚本运动，未接抓取闭环" if s.station else
                          "重力补偿已启用 · 参数为估算值" if s.cad else
                          "演示模型 · 无重力与碰撞，参数未辨识" if s.hr else
                          "控制量按当前模型定义，未设范围的执行器只读")
        self.name.setText(spec["name"][:20])
        self.name.setToolTip(spec["file"])
        self.connections[2].setText(f"虚拟 × {s.model.ncam}" if s.model.ncam else "未配置")
        self.signal.blockSignals(True)
        self.signal.clear()
        for i in s.joints:
            self.signal.addItem(s.joint_name(i),i)
        self.signal.blockSignals(False)
        self.signal.setEnabled(bool(s.joints))
        for box in (self.mode,self.group):
            box.blockSignals(True)
            box.setCurrentIndex(0)
            box.blockSignals(False)
        if s.hr:
            self.pose.bind()
        self.build_rows()
        self.show_section("scene" if editing else "pose" if s.hr else "status")
        self.change_joint()
        self.refresh()
        if not editing:
            self.log(spec["name"] + "  ·  模型加载完成")
        return True

    def select_current(self):
        self.tree.clearSelection()
        if self.sim:
            item = self.items.get(self.sim.spec["id"])
            if item:
                self.tree.setCurrentItem(item)
                item.setSelected(True)
                self.tree.scrollToItem(item)

    def open_model(self):
        self.set_running(False)
        path,_ = QFileDialog.getOpenFileName(self,"打开本地模型",str(ROOT / "models"),
                                              "模型与场景 (*.xml *.mjcf *.urdf *.json)")
        if path:
            self.external(path)

    def external(self, path):
        if Path(path).suffix.lower()==".json":
            self.builder.open_file(path)
            return
        for spec in self.cfg["scenes"]:
            if (ROOT/spec["file"]).resolve()==Path(path).resolve() and (spec["id"] in ("hr705","hr705_cad","hr705_epc") or spec.get("station")):
                self.load(spec)
                return
        self.load({"name": Path(path).stem, "id":"local", "file":str(Path(path).resolve())})

    def dragEnterEvent(self,event):
        urls = event.mimeData().urls()
        if urls and Path(urls[0].toLocalFile()).suffix.lower() in (".xml",".mjcf",".urdf",".json"):
            event.acceptProposedAction()

    def dropEvent(self,event):
        self.external(event.mimeData().urls()[0].toLocalFile())
        event.acceptProposedAction()

    def camera_home(self):
        if self.sim:
            self.sim.home_camera()
            self.canvas.dirty = True

    def set_running(self, on):
        if not on:
            self.disconnect_feed()
        self.running = on
        self.builder.controls()
        self.last = self.rate_wall = monotonic()
        self.rate_sim = self.sim.data.time if self.sim else 0
        self.credit = 0.
        self.play.setDisabled(on)
        self.pause_btn.setEnabled(on)
        self.state.setText("运行中" if on else "已暂停")
        self.step.setDisabled(on)
        self.connections[3].setText("计算中" if on else "0.00×")

    def start(self):
        if self.sim and not self.running:
            self.set_running(True)
            self.log("仿真已启动")

    def pause(self):
        if self.running:
            self.set_running(False)
            self.log("仿真已暂停")

    def toggle(self):
        self.pause() if self.running else self.start()

    def stop(self):
        self.set_running(False)
        self.end_recordings()
        self.manual()
        self.sim.target[:] = self.sim.data.ctrl
        self.pose.dirty = False
        self.state.setText("已停止")
        self.log("已停止，保留末帧。复位可恢复初姿")

    def robot_demo(self):
        if not self.sim.hr and not self.load(next(s for s in self.cfg["scenes"] if s["id"]=="hr705")):
            return
        self.demo.click()

    def toggle_demo(self, checked):
        self.disconnect_feed()
        self.sim.set_demo(checked)
        if checked:
            self.pose.dirty = False
            self.set_running(True)
        self.log("开始双臂动作演示" if checked else "退出动作演示，保持末次目标")

    def restore_controls(self):
        self.manual()
        self.pose.dirty = False
        self.sim.target[:] = self.sim.rest
        self.update_rows()
        self.log("已恢复初始控制目标，下一物理步生效")

    def single_step(self):
        if self.sim and not self.running:
            self.state.setText("已暂停")
            self.advance(1)

    def reset(self):
        if self.sim:
            self.set_running(False)
            self.ack_hit.hide()
            self.end_recordings()
            self.sim.reset()
            self.builder.controls()
            if self.sim.hr:
                self.pose.read()
            self.demo.setChecked(False)
            self.trace.points.clear()
            self.torque.points.clear()
            self.refresh()
            self.log("已恢复初始状态")

    def ack_collision(self):
        hit=self.sim.collision
        if not hit or not hit.pending:
            return
        if isinstance(self.feed,Bridge):
            self.feed.ack(hit.event)
        else:
            self.manual()
            self.sim.hold()
            hit.pending=False
            self.set_running(False)
            self.log("仿真碰撞已确认，请给出新的运动目标")
        self.ack_hit.hide()
        self.builder.controls()

    def bridge_tick(self):
        b=self.feed
        try:
            b.poll()
            if b.moving and not self.sim.collision.pending:
                self.run_clock()
            else:
                self.last=monotonic()
                self.credit=0.
            if b is not self.feed:
                return
            b.publish()
            if self.ack_hit.isHidden()==self.sim.collision.pending:
                self.ack_hit.setVisible(self.sim.collision.pending)
                self.builder.controls()
            self.source.bridge.update_state(b)
            while b.events:
                self.log(*b.events.popleft())
        except (ValueError,OSError,OverflowError) as exc:
            self.pause()
            self.log("双向仿真已停止 · "+str(exc),True)

    def tick(self):
        if not self.sim:
            return
        if isinstance(self.feed,Bridge):
            self.bridge_tick()
        else:
            if self.feed:
                self.poll_feed()
            if self.running:
                self.run_clock()
        if self.canvas.dirty:
            self.canvas.refresh()

    def run_clock(self):
        now = monotonic()
        self.credit += min(now-self.last,.1)*[.25,.5,1,2][self.speed.currentIndex()]
        self.last = now
        dt = self.sim.model.opt.timestep
        n = int(self.credit/dt)
        if n:
            self.credit -= n*dt
            self.advance(min(n,250))
        if self.running and now-self.rate_wall >= .5:
            rate = (self.sim.data.time-self.rate_sim)/(now-self.rate_wall)
            self.connections[3].setText(f"{rate:.2f}×")
            self.rate_wall, self.rate_sim = now, self.sim.data.time

    def advance(self, n):
        try:
            self.sim.step(n)
            hit=self.sim.collision
            if hit and hit.pending:
                self.demo.setChecked(False)
                if not isinstance(self.feed,Bridge):
                    self.set_running(False)
                if self.ack_hit.isHidden():
                    first=hit.last_hit["points"][0]
                    body=first["link"]
                    if self.sim.workcell:
                        geom=self.sim.model.geom(first["obstacle"]).id
                        uid=self.sim.workcell.pick.get(geom)
                        obj=next((o for o in self.builder.items if o.uid==uid),None)
                        if obj:
                            body+=f" 接触 {obj.name}"
                    self.ack_hit.setText(f"确认仿真碰撞 #{hit.event} · {hit.magnitude:.2f} N")
                    self.ack_hit.show()
                    self.builder.controls()
                    self.log(f"仿真碰撞 #{hit.event} · {body} · {self.sim.data.time:.3f} s · 合力 {hit.magnitude:.2f} N",True)
            self.refresh()
            if self.rec:
                self.rec.append(self.sim.data)
            if self.video:
                self.video.write(self.canvas.image,self.sim.data.time)
        except Exception as exc:
            self.set_running(False)
            self.end_recordings()
            self.error("仿真已暂停",exc)

    def update_contact(self):
        hit=self.sim.collision
        extra=f"   障碍物合力 {hit.magnitude:.2f} N" if hit else ""
        self.contact.setText(f"接触点  {self.sim.data.ncon}"+extra)

    def refresh(self):
        m,d = self.sim.model,self.sim.data
        self.time.setText(f"{d.time:.3f} s")
        self.update_contact()
        self.stat.setText(f"自由度 {m.nv}    执行器 {m.nu}    步长 {m.opt.timestep*1000:g} ms    ")
        self.update_rows()
        if self.sim.hr and self.pose.isVisible():
            self.pose.sync()
        self.sample_trace()
        self.canvas.refresh()

    def change_tab(self, i):
        self.pages.setCurrentIndex(i)
        self.tabs.button(i).setChecked(True)
        self.signal.setVisible(i in (1,2,3))
        self.live.setVisible(i in (1,2))
        self.sample_trace()

    def change_joint(self):
        self.trace.points.clear()
        self.torque.points.clear()
        self.measured = None
        self.comparison.setText("选择旋转关节后导入实测数据。使用最近 8 秒仿真位置，无自动时移。")
        self.sample_trace()

    def sample_trace(self):
        i = self.signal.currentData()
        if i is None:
            self.live.clear()
            self.trace.update()
            self.torque.update()
            return
        s = self.sim
        q,_,unit = s.joint_values(i)
        effort = s.data.qfrc_actuator[s.model.jnt_dofadr[i]]
        self.trace.append(s.data.time,q)
        self.torque.append(s.data.time,effort)
        if self.pages.currentIndex()==2:
            self.live.setText(f"仿真执行器  {effort:.3f} " + ("N·m" if unit=="°" else "N"))
        else:
            self.live.setText(f"{q:.2f}{unit}")
        if self.measured is not None and self.pages.currentIndex()==3:
            self.comparison.setText(metrics(self.trace.points,self.measured))

    def import_data(self):
        self.change_tab(3)
        i = self.signal.currentData()
        if i is None or self.sim.joint_values(i)[2]!="°":
            self.comparison.setText("当前仅支持旋转关节，请选择对应关节。")
            return
        self.pause()
        path,_ = QFileDialog.getOpenFileName(self,"载入实测关节数据",str(ROOT),"CSV (*.csv)")
        if path:
            try:
                self.measured = reference(path,self.sim.joint_name(i))
                self.sample_trace()
                self.log("已载入实测参考  "+Path(path).name)
            except (OSError,ValueError,TypeError) as exc:
                self.measured = None
                self.comparison.setText("载入失败，请检查实测文件。")
                self.error("实测数据载入失败",exc)

    def video_clicked(self, checked):
        if not checked:
            self.stop_video()
            return
        try:
            self.video = Video(self.cfg,self.canvas.image,self.sim.data.time)
            self.video_btn.setText("结束录像")
            self.log("录像中，按仿真时间录制。暂停时不追加帧")
        except Exception as exc:
            self.video_btn.setChecked(False)
            self.error("录像启动失败",exc)

    def stop_video(self):
        video, self.video = self.video,None
        self.video_btn.setChecked(False)
        self.video_btn.setText("录像")
        if video:
            try:
                video.close()
                self.log("录像已保存  "+video.path.name)
            except Exception as exc:
                self.error("录像保存失败",exc)

    def end_recordings(self):
        self.stop_video()
        self.stop_record()

    def replay(self):
        self.pause()
        self.stop_video()
        path,_ = QFileDialog.getOpenFileName(self,"录像回放",str(ROOT/self.cfg["output"]),"MP4 (*.mp4)")
        if path:
            try:
                dialog = Playback(self,Path(path))
                dialog.exec()
                dialog.deleteLater()
            except Exception as exc:
                self.error("录像打开失败",exc)

    def record_clicked(self, checked):
        if not checked:
            self.stop_record()
            return
        try:
            self.rec = Recorder(self.cfg, self.sim)
            self.record.setText("结束记录")
            self.log("正在记录仿真状态，暂停时不追加数据")
        except OSError as exc:
            self.record.setChecked(False)
            self.error("无法写入",exc)

    def stop_record(self):
        if self.rec:
            try:
                self.rec.close()
                self.log("记录已保存  " + self.rec.path.name)
            except OSError as exc:
                self.error("记录保存失败",exc)
            self.rec = None
        self.record.setChecked(False)
        self.record.setText("记录")

    def capture(self):
        try:
            path = output_file(self.cfg,"png")
            if self.canvas.dirty:
                self.canvas.refresh()
            if not self.canvas.image.save(str(path)):
                raise OSError(str(path))
            self.log("截图已保存  " + path.name)
        except OSError as exc:
            self.error("截图保存失败",exc)

    def show_output(self):
        try:
            folder = output_file(self.cfg,"csv").parent
            if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder))):
                self.log(f"输出路径  {folder}")
        except OSError as exc:
            self.error("无法打开目录",exc)

    def model_info(self):
        s = self.sim
        m = s.model
        QMessageBox.information(self,"模型信息",
            f"{s.spec['name']}\n{s.spec['file']}\n\n自由度 {m.nv}    执行器 {m.nu}    几何体 {m.ngeom}\n"
            f"关节 {m.njnt}    传感器 {m.nsensor}    模型相机 {m.ncam}\n步长 {1000*m.opt.timestep:g} ms")

    def sensors(self):
        m,d = self.sim.model,self.sim.data
        lines = []
        for i in range(m.nsensor):
            address = m.sensor_adr[i]
            values = d.sensordata[address:address+m.sensor_dim[i]]
            lines.append(f"{m.sensor(i).name or i}    {values[:6]}")
        QMessageBox.information(self,"传感器读数", "\n".join(lines[:20]) or "当前模型没有配置传感器。")

    def connections_info(self):
        QMessageBox.information(self,"相机与连接状态",
            f"小脑 {self.connections[0].text()}    ROS 2 {self.connections[1].text()}。\n当前模型包含 {self.sim.model.ncam} 个虚拟相机。\n视口使用自由相机，未接入真实图像。")

    def toggle_contacts(self):
        flags = self.sim.opt.flags
        idx = mj.mjtVisFlag.mjVIS_CONTACTPOINT
        flags[idx] = not flags[idx]
        self.canvas.dirty = True
        self.log("接触点显示已"+("开启" if flags[idx] else "关闭"))

    def set_fps(self):
        fps,ok = QInputDialog.getInt(self,"刷新帧率","本次会话目标帧率",self.cfg["fps"],1,120)
        if ok:
            self.cfg["fps"] = fps
            self.timer.start(round(1000/fps))
            self.log(f"目标帧率已设为 {fps} FPS")

    def set_output(self):
        path = QFileDialog.getExistingDirectory(self,"选择本次会话输出目录",str(ROOT/self.cfg["output"]))
        if path:
            self.cfg["output"] = path
            self.log("后续文件将保存到 "+path)

    def show_config(self):
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(ROOT/"config")))

    def show_readme(self):
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(ROOT/"README.md")))

    def about(self):
        QMessageBox.information(self,"关于 i-Sim",f"i-Sim 智能机器人仿真平台  0.7\nPySide6  ·  MuJoCo {mj.mj_versionString()}\n本地开发版")

    def help(self):
        self.pause()
        QMessageBox.information(self,"操作帮助",
            "空格   启动 / 暂停       Ctrl + →   单步\nBackspace   复位       F   还原视角\n"
            "Ctrl + O   打开模型，也可拖入模型文件。\n\n"
            "左键旋转，右键平移，滚轮缩放。\n"
            "「场景搭建」中左键拖动物体或轴端，Shift 调深度，Ctrl 吸附 10 mm。可保存 JSON 或导出 XML。\n"
            "右侧展开「小脑 V3.0」可选 EPC 直连、UDP、CSV 或 EPC 双向仿真。\n"
            "EPC 直连默认同步首帧。调姿仅接管本组仿真，可点「恢复本组跟随」。真机发送未启用。\n"
            "HR705 可拖动腕部圆点，按 Shift 拖动改变深度。\n位姿控制支持滑块和数值输入，选「关节限位」设置各轴上下限。\n"
            "暂停保留记录，停止保留末帧，复位回到初姿。\n"
            "录像按仿真时钟写 MP4，记录按界面更新写 CSV。")

    def closeEvent(self,event):
        self.timer.stop()
        self.source.epc.disconnect()
        self.disconnect_feed()
        self.end_recordings()
        if self.canvas.view:
            self.canvas.view.close()
        event.accept()
