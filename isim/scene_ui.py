"""HR705 scene authoring. Transform edits are immediate, structural edits recompile MJCF."""
from dataclasses import replace
from pathlib import Path

from PySide6.QtCore import Qt, QIODevice, QSaveFile, QSignalBlocker
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (QCheckBox,QColorDialog,QComboBox,QFileDialog,QHBoxLayout,
                               QLineEdit,QPushButton,QSizePolicy,QVBoxLayout,QWidget)

from . import scene
from .engine import ROOT
from .pose_ui import number,scroller
from .widgets import label,panel


class SceneEditor(QWidget):
    def __init__(self,win):
        super().__init__()
        self.win=win
        self.items=scene.defaults()
        self.selected=1
        self.previous=[]
        self.future=[]
        self.start_drag=None
        self.path=None
        root=QVBoxLayout(self)
        root.setContentsMargins(2,1,2,2)
        root.setSpacing(5)
        def row(parent):
            layout=QHBoxLayout()
            layout.setSpacing(5)
            parent.addLayout(layout)
            return layout
        def action(layout,text,fn):
            b=QPushButton(text)
            b.clicked.connect(lambda:fn())
            layout.addWidget(b)
            return b
        files=row(root)
        self.open_btn=action(files,"打开",self.open_dialog)
        self.save_btn=action(files,"保存",lambda:self.save_dialog(False))
        self.xml_btn=action(files,"导出 XML",lambda:self.save_dialog(True))
        inner,column=panel(False,1,5,"")
        self.scroll=scroller(inner)
        root.addWidget(self.scroll,1)
        add=row(column)
        self.kind=QComboBox()
        for k,(text,_,_) in scene.PRESETS.items():
            self.kind.addItem(text,k)
        add.addWidget(self.kind,1)
        self.add_btn=action(add,"+ 添加",self.add)
        select=row(column)
        self.objects=QComboBox()
        self.objects.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
        self.objects.currentIndexChanged.connect(self.change_selection)
        select.addWidget(self.objects,1)
        self.copy_btn=action(select,"复制",lambda:self.add(True))
        self.delete_btn=action(select,"删除",self.remove)
        self.props,fields=panel(False,0,4,"")
        column.addWidget(self.props)
        meta=row(fields)
        self.title=QLineEdit()
        self.title.setMaxLength(32)
        self.title.setPlaceholderText("物体名称")
        self.title.editingFinished.connect(self.rename)
        meta.addWidget(self.title,1)
        self.tint=action(meta,"颜色",self.pick_color)
        self.enabled=QCheckBox("碰撞")
        self.enabled.clicked.connect(self.change_contact)
        meta.addWidget(self.enabled)
        def triple(text,low,high,step,callback):
            header=label(text,"sub")
            fields.addWidget(header)
            line=row(fields)
            boxes=[]
            for i in range(3):
                box=number(low,high,"",step)
                box.setDecimals(1)
                box.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
                box.valueChanged.connect(lambda v,k=i:callback(k,v))
                line.addWidget(box,1)
                boxes.append(box)
            return header,boxes
        _,self.xyz=triple("位置 mm      X  /  Y  /  Z",-10000,10000,10,lambda i,v:self.edit_axis("xyz",i,v))
        _,self.rpy=triple("旋转 °        Rx  /  Ry  /  Rz",-360,360,5,lambda i,v:self.edit_axis("rpy",i,v))
        self.dim_title,self.dims=triple("",1,10000,10,lambda i,v:self.edit_axis("dims",i,v))
        self.tip="左键拖动物体，Shift 调深度。拖动彩色轴可沿单轴移动，Ctrl 吸附到 10 mm 网格。"
        self.hint=label(self.tip,"sub")
        self.hint.setWordWrap(True)
        column.addWidget(self.hint)
        column.addStretch()
        self.note=label("","note")
        self.note.setWordWrap(True)
        self.note.hide()
        root.addWidget(self.note)
        history=row(root)
        self.undo_btn=action(history,"撤销",lambda:self.undo(False))
        self.redo_btn=action(history,"重做",lambda:self.undo(True))
        self.clear_btn=action(history,"清空",lambda:self.commit((),None))
        self.default_btn=action(history,"默认",lambda:self.commit(scene.defaults(),1))

    @property
    def current(self):
        return next((o for o in self.items if o.uid==self.selected),None)

    def notify(self,text=""):
        self.note.setText(text)
        self.note.setVisible(bool(text))
        if text:
            self.win.status.setText(text)

    def active(self):
        return self.win.sim is not None and self.win.sim.workcell is not None

    def available(self):
        return self.active() and not self.win.feed and not self.win.sim.collision.pending

    def controls(self):
        can=self.available()
        obj=self.current
        for control in (self.add_btn,self.kind,self.open_btn,self.default_btn):
            control.setEnabled(can)
        for control in (self.copy_btn,self.delete_btn,self.enabled,self.tint,self.title,*self.dims):
            control.setEnabled(can and bool(obj))
        self.undo_btn.setEnabled(can and bool(self.previous))
        self.redo_btn.setEnabled(can and bool(self.future))
        self.clear_btn.setEnabled(can and bool(self.items))
        self.hint.setText(self.tip if can else "可调整位置和旋转。修改结构前请确认报警并断开接收。")

    def change_selection(self):
        self.selected=self.objects.currentData()
        self.sync()

    def sync(self):
        obj=self.current
        if not obj and self.items:
            obj=self.items[0]
            self.selected=obj.uid
        with QSignalBlocker(self.objects):
            self.objects.clear()
            for o in self.items:
                self.objects.addItem(o.name,o.uid)
            self.objects.setCurrentIndex(self.objects.findData(self.selected) if obj else -1)
            self.objects.setPlaceholderText("暂无物体")
        self.props.setVisible(bool(obj))
        self.win.canvas.selected_uid=self.selected if self.active() and self.isVisible() else None
        self.win.canvas.update()
        self.controls()
        if not obj:
            return
        self.title.setText(obj.name)
        self.enabled.setChecked(obj.contact)
        self.tint.setVisible(bool(obj.color))
        self.tint.setStyleSheet(f"border: 2px solid {obj.color};" if obj.color else "")
        self.dim_title.setVisible(bool(obj.dims))
        self.dim_title.setText({1:"尺寸 mm     直径",2:"尺寸 mm     直径  /  总高",
                                3:"尺寸 mm     长 X  /  宽 Y  /  高 Z"}.get(len(obj.dims),""))
        for i,box in enumerate(self.dims):
            box.setVisible(i<len(obj.dims))
        self.sync_fields()

    def sync_fields(self):
        obj=self.current
        for fields,values in [(self.xyz,obj.xyz),(self.rpy,obj.rpy),(self.dims,obj.dims)]:
            for box,v in zip(fields,values):
                with QSignalBlocker(box):
                    box.setValue(v)

    def remember(self,old):
        if old[0]!=self.items:
            self.previous=(self.previous+[old])[-50:]
            self.future.clear()
        self.controls()

    def commit(self,items,uid,history=True,keep_pose=True):
        if not self.available():
            self.controls()
            return False
        old=(self.items,self.selected)
        if self.items!=items:
            # Undo a single transform in place without recompiling the CAD meshes.
            diff=[(a,b) for a,b in zip(self.items,items) if a!=b]
            if (keep_pose and len(items)==len(self.items) and len(diff)==1 and
                    replace(diff[0][0],xyz=diff[0][1].xyz,rpy=diff[0][1].rpy)==diff[0][1]):
                if not self.move(diff[0][1]):
                    return False
            elif not self.win.load(self.win.sim.spec,layout=items,editing=True,keep_pose=keep_pose):
                return False
        self.items,self.selected=items,uid
        self.notify()
        self.sync()
        if history:
            self.remember(old)
        return True

    def undo(self,forward):
        src,dest=(self.future,self.previous) if forward else (self.previous,self.future)
        old=(self.items,self.selected)
        if src and self.commit(*src[-1],history=False):
            src.pop()
            dest.append(old)
            self.controls()

    def add(self,copy=False):
        uid=max([o.uid for o in self.items]+[0])+1
        if copy and self.current:
            obj=self.current
            distance=(obj.dims[1] if len(obj.dims)==3 else obj.dims[0] if obj.dims else 500)+50
            new=replace(obj,uid=uid,name=obj.name[:27]+" 副本",xyz=(obj.xyz[0],obj.xyz[1]+distance,obj.xyz[2]))
        else:
            new=scene.preset(self.kind.currentData(),uid)
            # Separate newly added items so the previous object remains pickable.
            taken={o.xyz for o in self.items}
            while new.xyz in taken:
                x,y,z=new.xyz
                new=replace(new,xyz=(x,y+250,z))
        self.commit(self.items+(new,),uid)

    def remove(self):
        items=tuple(o for o in self.items if o.uid!=self.selected)
        self.commit(items,items[-1].uid if items else None)

    def rename(self):
        obj=self.current
        if obj and self.available():
            title=self.title.text().strip() or obj.name
            old=self.items,self.selected
            self.items=tuple(replace(o,name=title) if o==obj else o for o in self.items)
            self.win.sim.workcell.items=self.items
            self.remember(old)
            self.sync()

    def replace_object(self,obj):
        self.commit(tuple(obj if o.uid==obj.uid else o for o in self.items),obj.uid)

    def pick_color(self):
        obj=self.current
        c=QColorDialog.getColor(QColor(obj.color),self,"物体颜色")
        if c.isValid():
            self.replace_object(replace(obj,color=c.name()))

    def change_contact(self,on):
        self.replace_object(replace(self.current,contact=on))
        self.sync()

    def edit_axis(self,key,i,value):
        obj=self.current
        if not obj or not self.active():
            return
        vec=list(getattr(obj,key))
        vec[i]=value
        updated=replace(obj,**{key:tuple(vec)})
        if key=="dims":
            self.replace_object(updated)
            self.sync_fields()
        else:
            old=self.items,self.selected
            self.move(updated)
            self.remember(old)

    def move(self,obj):
        win=self.win
        try:
            win.sim.workcell.move(win.sim,obj)
            self.items=win.sim.workcell.items
            self.notify()
            win.canvas.dirty=True
            win.update_contact()
            if win.feed and win.feed.session=='bridge' and win.feed.record:
                from .epc_bridge import encode
                win.feed.record.write(encode(dict(type='fixture',run_id=win.feed.run_id,
                    sim_s=win.sim.data.time,obstacle=obj.geom,xyz_mm=obj.xyz,rpy_deg=obj.rpy)))
        except (ValueError,OSError) as exc:
            self.notify(str(exc))
        self.sync_fields()
        return obj in self.items

    def begin_drag(self,uid):
        self.selected=uid
        self.win.show_section('scene')
        self.start_drag=(self.items,uid)

    def drag_to(self,xyz):
        if self.current and self.start_drag and self.active():
            self.move(replace(self.current,xyz=tuple(round(float(x)*1000,1) for x in xyz)))

    def finish_drag(self):
        if self.start_drag:
            self.remember(self.start_drag)
            self.start_drag=None

    def open_file(self,path):
        try:
            items=scene.read_scene(path)
        except (OSError,TypeError,ValueError,OverflowError,RecursionError) as exc:
            self.notify(f"打开失败 · {exc}")
            return False
        if self.win.feed or (self.active() and not self.available()):
            self.notify("打开工位前请先确认报警并断开接收")
            return False
        uid=items[0].uid if items else None
        if self.active():
            if not self.commit(items,uid,keep_pose=False):
                return False
        else:
            spec=next(s for s in self.win.cfg["scenes"] if s["id"]=="hr705_epc")
            old=self.items,self.selected
            if not self.win.load(spec,layout=items,editing=True):
                return False
            self.selected=uid
            self.remember(old)
        self.notify()
        self.win.show_section("scene")
        self.path=None if scene.ASSETS.resolve() in Path(path).resolve().parents else Path(path)
        self.win.log("场景已打开 · "+str(path))
        return True

    def save_file(self,path,xml=False):
        try:
            path=Path(path)
            if (scene.ASSETS.resolve() in path.resolve().parents or path.resolve()==(ROOT/"config/app.json").resolve()
                    or path.resolve() in [(ROOT/s["file"]).resolve() for s in self.win.cfg["scenes"]]):
                raise ValueError("请另存到模型源目录之外")
            blob=(scene.xml(self.items) if xml else scene.serialize(self.items)).encode()
            f=QSaveFile(str(path))
            if not f.open(QIODevice.WriteOnly) or f.write(blob)!=len(blob) or not f.commit():
                raise OSError(f.errorString())
        except (OSError,ValueError) as exc:
            self.notify(f"保存失败 · {exc}")
            return False
        if not xml:
            self.path=path
        self.notify()
        self.win.log("场景已保存 · "+str(path))
        return True

    def open_dialog(self):
        path,_=QFileDialog.getOpenFileName(self,"打开场景",str(self.path or ROOT),"i-Sim 场景 (*.json)")
        if path:
            self.open_file(path)

    def save_dialog(self,xml):
        name=self.path or ROOT/"我的工位.json"
        suffix=".xml" if xml else ".json"
        path,_=QFileDialog.getSaveFileName(self,"导出 MuJoCo XML" if xml else "保存场景",
             str(name.with_suffix(suffix)),"MuJoCo (*.xml)" if xml else "i-Sim 场景 (*.json)")
        if path:
            self.save_file(path if path.lower().endswith(suffix) else path+suffix,xml)
