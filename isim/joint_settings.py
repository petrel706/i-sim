"""Per-model HR705 command limits."""
import json
from pathlib import Path

import numpy as np
from PySide6.QtCore import QSaveFile, QIODevice

from .hr705_axes import CONVENTION, REVERSED


class JointSettings:
    def __init__(self, sim, path):
        self.sim = sim
        self.path = Path(path) if path is not None else None
        self.key = sim.spec["id"]
        self.defaults = sim.model.actuator_ctrlrange.copy()
        self.home = sim.rest.copy()
        self.error = ""
        try:
            self.apply(self.load().get(self.key,{}))
        except (OSError,ValueError,TypeError,OverflowError) as exc:
            self.error = f"关节设置未加载，已用模型默认值 · {exc}"

    def load(self):
        if self.path is None or not self.path.exists():
            return {}
        data = json.loads(self.path.read_text(encoding="utf-8"))
        if not isinstance(data,dict):
            raise ValueError("关节设置需要 JSON 对象")
        # Migrate only this scene in memory. Persist its version on the next explicit save.
        entries=data.get(self.key)
        if isinstance(entries,dict):
            version=entries.get("_axis_convention")
            if version is None:
                for name in REVERSED.intersection(entries):
                    bounds=entries[name]
                    if isinstance(bounds,list) and len(bounds)==2 and all(type(x) in (int,float) for x in bounds):
                        entries[name]=[-bounds[1],-bounds[0]]
                entries["_axis_convention"]=CONVENTION
            elif version!=CONVENTION:
                raise ValueError("关节限位的轴向版本不匹配")
        return data

    def validate(self, entries):
        if not isinstance(entries,dict):
            raise ValueError("轴组设置格式错误")
        limits = self.defaults.copy()
        for i in range(len(limits)):
            name = self.sim.model.actuator(i).name
            if name not in entries:
                continue
            row = entries[name]
            if not isinstance(row,list) or len(row)!=2 or any(type(x) not in (int,float) for x in row):
                raise ValueError(f"{name} 参数格式错误")
            lo,hi = np.radians(row)
            if not self.defaults[i,0]-1e-10<=lo<hi<=self.defaults[i,1]+1e-10:
                raise ValueError(f"{name} 下限须小于上限，且在模型范围内")
            limits[i] = np.clip([lo,hi],*self.defaults[i])
        return limits

    def apply(self, entries):
        s = self.sim
        limits = self.validate(entries)
        s.model.actuator_ctrlrange[:] = limits
        for arm in s.motion.arms.values():
            arm.limits = limits[arm.act].copy()
        s.rest[:] = self.home
        for values in (s.data.ctrl,s.target,s.rest):
            np.clip(values,*limits.T,out=values)

    def save(self, changes):
        if self.path is None:
            raise ValueError("当前会话未启用限位保存")
        data = self.load()
        entries = data.setdefault(self.key,{})
        if not isinstance(entries,dict):
            raise ValueError("轴组设置格式错误")
        entries["_axis_convention"]=CONVENTION
        for name,setting in changes.items():
            if setting is None:
                entries.pop(name,None)
            else:
                entries[name] = setting
        self.validate(entries)
        payload = (json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+"\n").encode()
        file = QSaveFile(str(self.path))
        if not file.open(QIODevice.WriteOnly) or file.write(payload)!=len(payload) or not file.commit():
            raise OSError(file.errorString())
        self.apply(entries)
