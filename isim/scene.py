"""Editable HR705 workcell. Geometry uses millimetres and fixed-axis RPY in the editor."""
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .motion import rotation

ASSETS = Path(__file__).resolve().parents[1]/"models/hr705"
TEMPLATE = ASSETS/"hr705_epc.xml"
FORMAT = "isim.hr705.scene/1"
# All primitive dimensions are full lengths, not MuJoCo half lengths.
PRESETS = {
    "box": ("长方体",(180,160,120),"#ff6117"),
    "sphere": ("球体",(150,),"#35d2ba"),
    "cylinder": ("圆柱体",(140,280),"#609ef7"),
    "capsule": ("胶囊体",(90,300),"#f3b84b"),
    "wall": ("隔板",(50,700,700),"#6b8ead"),
    "bench": ("工作台",(),""),
    "jig": ("定位夹具",(),""),
    "board": ("PCB 电路板",(),""),
}
DEFAULT_POS = {"bench":(840,0,810),"jig":(850,-280,873),"board":(850,280,860),
               "wall":(1050,0,1100)}
LIMIT = 40


@dataclass(frozen=True)
class Item:
    uid: int
    kind: str
    name: str
    xyz: tuple
    rpy: tuple=(0.,0.,0.)
    dims: tuple=()
    color: str=""
    contact: bool=True

    @property
    def quat(self):
        q=np.empty(4)
        mj.mju_mat2Quat(q,rotation(self.rpy).ravel())
        return q

    @property
    def body(self):
        return f"fixture_{self.uid}"

    @property
    def geom(self):
        return "epc_obstacle" if self.uid==1 else f"epc_obstacle_{self.uid}"

    def validate(self):
        if type(self.uid)!=int or not 1<=self.uid<=1000000 or not isinstance(self.kind,str) or self.kind not in PRESETS:
            raise ValueError("无效的物体编号或类型")
        if not isinstance(self.name,str) or not self.name.strip() or len(self.name)>32 or type(self.contact)!=bool:
            raise ValueError("请检查名称和碰撞开关")
        if not isinstance(self.color,str) or (not re.fullmatch('#[a-fA-F0-9]{6}',self.color) if self.dims else self.color!=''):
            raise ValueError("颜色格式错误")
        for values,n,lo,hi in [(self.xyz,3,-10000,10000),(self.rpy,3,-360,360),
                               (self.dims,len(PRESETS[self.kind][1]),1,10000)]:
            if len(values)!=n or any(type(v) not in (float,int) or not lo<=v<=hi for v in values):
                raise ValueError("请检查位置、角度或尺寸范围")
        if self.kind=="capsule" and self.dims[1]<=self.dims[0]:
            raise ValueError("胶囊总高必须大于直径")

    def add(self,world):
        def vector(arr):
            return " ".join(f"{x:.12g}" for x in arr)
        body=ET.SubElement(world,'body',name=self.body,mocap='true',
                           pos=vector(np.array(self.xyz)*.001),quat=vector(self.quat))
        if self.dims:
            size=np.array(self.dims)/2000
            if self.kind=="capsule":
                size[1]-=size[0]
            rgb=[int(self.color[i:i+2],16)/255 for i in (1,3,5)]
            ET.SubElement(body,'geom',type="box" if self.kind=="wall" else self.kind,
                          size=vector(size),rgba=vector(rgb+[1]))
        else:
            # Reuse only the built-in assets. Replicate expansions keep unique name suffixes.
            doc=ET.parse(ASSETS/(self.kind+".xml")).getroot()
            body.extend(list(doc.find('body') if self.kind=='bench' else doc))
        for i,g in enumerate(body.iter("geom")):
            g.set("name",self.geom if i==0 else f"{self.geom}_part{i}")
            # Environment collides with robot (bit 1), never with other fixtures.
            g.set("contype","2" if self.contact else "0")
            g.set("conaffinity","1" if self.contact else "0")


def preset(kind,uid):
    label,dims,color=PRESETS[kind]
    return Item(uid,kind,f"{label} {uid}",DEFAULT_POS.get(kind,(650,0,1100)),dims=dims,color=color)


def defaults():
    g=ET.parse(TEMPLATE).find("./worldbody/geom[@name='epc_obstacle']")
    def mm(key,scale):
        return tuple(round(float(x)*scale,6) for x in g.get(key).split())
    return (Item(1,'box','橙色障碍物',mm('pos',1000),dims=mm('size',2000),color='#ff6117'),)


def validate(items):
    if len(items)>LIMIT:
        raise ValueError(f"单个场景最多 {LIMIT} 个物体")
    for item in items:
        item.validate()
    if len({item.uid for item in items})!=len(items):
        raise ValueError("物体编号重复")


def xml(items):
    validate(items)
    root=ET.parse(TEMPLATE).getroot()
    inc=root.find("include")
    inc.set('file',(ASSETS/inc.get('file')).as_posix())
    world=root.find('worldbody')
    world.remove(world.find("geom[@name='epc_obstacle']"))
    for obj in items:
        obj.add(world)
    ET.indent(root)
    return ET.tostring(root,encoding="unicode")


def serialize(items):
    validate(items)
    return json.dumps(dict(format=FORMAT,objects=[asdict(i) for i in items]),
                      ensure_ascii=False,indent=2,allow_nan=False)+"\n"


def read_scene(path):
    path=Path(path)
    if path.stat().st_size>256*1024:
        raise ValueError("场景文件过大")
    data=json.loads(path.read_text(encoding='utf-8-sig'))
    if not isinstance(data,dict) or data.get("format")!=FORMAT or not isinstance(data.get("objects"),list):
        raise ValueError("请打开 i-Sim 场景 JSON 文件")
    items=[]
    for row in data["objects"]:
        if not isinstance(row,dict) or any(not isinstance(row.get(k),list) for k in ("xyz","rpy","dims")):
            raise ValueError("物体参数格式错误")
        items.append(Item(**{**row,**{k:tuple(row[k]) for k in ("xyz","rpy","dims")}}))
    validate(items)
    return tuple(items)


class Workcell:
    """Mocap bodies move without invalidating static meshes or broad-phase bounds."""
    def __init__(self,model,items):
        self.items=items
        self.ids={it.uid:model.body(it.body).mocapid[0] for it in items}
        by_body={model.body(it.body).id:it.uid for it in items}
        self.pick={g:by_body[b] for g,b in enumerate(model.geom_bodyid) if b in by_body}
        self.probe=mj.MjData(model)
        self.key=model.key("home").id
        mj.mj_resetDataKeyframe(model,self.probe,self.key)
        mj.mj_forward(model,self.probe)
        self.check(self.probe)

    def check(self,d,uid=None):
        for i in range(d.ncon):
            c=d.contact[i]
            if c.dist < -1e-7 and any(g in self.pick and (uid is None or self.pick[g]==uid) for g in c.geom):
                raise ValueError("物体与机器人重叠，请换个位置")

    def move(self,sim,obj):
        obj.validate()
        index=self.ids[obj.uid]
        # Reject penetration at both the current posture and the reset posture.
        m,d=sim.model,self.probe
        d.mocap_pos[:]=sim.data.mocap_pos
        d.mocap_quat[:]=sim.data.mocap_quat
        d.mocap_pos[index]=np.asarray(obj.xyz)/1000
        d.mocap_quat[index]=obj.quat
        for pos in (m.key_qpos[self.key],sim.data.qpos):
            d.qpos[:]=pos
            mj.mj_forward(m,d)
            self.check(d,obj.uid)
        m.key_mpos[self.key].reshape(-1,3)[index]=sim.data.mocap_pos[index]=d.mocap_pos[index]
        m.key_mquat[self.key].reshape(-1,4)[index]=sim.data.mocap_quat[index]=d.mocap_quat[index]
        mj.mj_forward(m,sim.data)
        self.items=tuple(obj if other.uid==obj.uid else other for other in self.items)
        sim.collision.sample(sim.model,sim.data)
