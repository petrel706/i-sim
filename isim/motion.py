"""HR705 local motion: world-frame wrist IK, position servos, CSV and feedback."""
import csv
from dataclasses import dataclass
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from .hr705_axes import CONVENTION, REVERSED


def rotation(rpy):
    """Fixed-axis roll/pitch/yaw in degrees."""
    r, p, y = np.radians(rpy)
    cr, cp, cy = np.cos([r,p,y])
    sr, sp, sy = np.sin([r,p,y])
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def euler(R):
    c = np.hypot(R[0,0],R[1,0])
    roll = math.atan2(R[2,1],R[2,2]) if c>1e-8 else math.atan2(-R[1,2],R[1,1])
    yaw = math.atan2(R[1,0],R[0,0]) if c>1e-8 else 0.
    return np.degrees([roll,math.atan2(-R[2,0],c),yaw])


class Arm:
    def __init__(self, sim, side):
        self.sim = sim
        m = sim.model
        self.body = m.body(f"J7_{side}_Link").id
        names = [f"J{n}_{side}_Joint" if sim.cad or (n,side)!=(7,"R") else "J7_R__Joint"
                 for n in range(1,8)]
        self.act = np.array([m.actuator(k).id for k in names])
        self.q = np.array([m.joint(k).qposadr[0] for k in names])
        self.v = np.array([m.joint(k).dofadr[0] for k in names])
        self.limits = m.actuator_ctrlrange[self.act].copy()
        self.scratch = mj.MjData(m)

    def pose(self):
        d = self.sim.data
        return d.xpos[self.body].copy(), d.xmat[self.body].reshape(3,3).copy()

    def solve(self, xyz, orientation=None, seed=None, plane=None):
        """Return a joint target only on convergence. Do not mutate the running model."""
        m, d = self.sim.model, self.scratch
        d.qpos[:] = self.sim.data.qpos
        if seed is not None:
            d.qpos[self.q] = seed
        d.qpos[self.q] = np.clip(d.qpos[self.q],*self.limits.T)
        jac = np.empty((6,m.nv))
        err = np.zeros(6)
        quat = np.empty(4)
        best, distance = None, float("inf")
        for iteration in range(90):
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
            err[:3] = xyz-d.xpos[self.body]
            if orientation is not None:
                delta = orientation @ d.xmat[self.body].reshape(3,3).T
                mj.mju_mat2Quat(quat,delta.ravel())
                mj.mju_quat2Vel(err[3:],quat,1.)
            if plane is not None:
                # Match screen coordinates while leaving depth free at a joint limit.
                err[:2] = plane @ err[:3]
                err[2] = 0.
                dist = np.linalg.norm(err[:2])
                if dist < distance:
                    distance, best = dist, d.qpos[self.q].copy()
            if np.linalg.norm(err[:3]) < .00035 and np.linalg.norm(err[3:]) < .0015:
                return d.qpos[self.q].copy()
            mj.mj_jacBody(m,d,jac[:3],jac[3:],self.body)
            rows = 3 if orientation is None else 6
            J = jac[:rows,self.v]
            if plane is not None:
                rows = 2
                J = plane @ J
            if rows == 6:
                J[3:] *= .28
                err[3:] *= .28
            for _ in range(7):
                dq = J.T @ np.linalg.solve(J @ J.T + .0004*np.eye(rows), err[:rows])
                now = d.qpos[self.q]
                blocked = ((now<=self.limits[:,0]) & (dq<0)) | ((now>=self.limits[:,1]) & (dq>0))
                if not blocked.any():
                    break
                J[:,blocked] = 0
            if np.linalg.norm(dq)<1e-7:
                break
            q = d.qpos[self.q] + dq/max(1., np.max(np.abs(dq))/.16)
            d.qpos[self.q] = np.clip(q,*self.limits.T)
        if plane is not None and distance < .002:
            return best
        raise ValueError("在当前关节范围内未找到解，请缩短位移或取消姿态约束。")


def checked(m, ids, values):
    vals = np.asarray(values, dtype=float)
    if vals.shape != (len(ids),) or not np.isfinite(vals).all():
        raise ValueError("关节数据维度错误或包含非有限值")
    low,high = m.actuator_ctrlrange[ids].T
    bad = np.flatnonzero((vals < low-1e-9) | (vals > high+1e-9))
    if bad.size:
        k = bad[0]
        raise ValueError(f"{m.actuator(int(ids[k])).name} 目标 {vals[k]:.3f} rad 超出 "
                         f"[{low[k]:.3f}, {high[k]:.3f}]，请核对零位、方向和单位")
    return np.clip(vals,low,high)


def named_frame(m, names, radians):
    """Return canonical actuator order for a named subset of model joints."""
    if not names or len(names)!=len(radians) or not all(isinstance(k,str) for k in names):
        raise ValueError("关节名称与位置数量不匹配")
    lookup = {m.actuator(i).name:i for i in range(m.nu)}
    if "J7_R__Joint" in lookup:
        lookup["J7_R_Joint"] = lookup["J7_R__Joint"]
    elif "J7_R_Joint" in lookup:
        lookup["J7_R__Joint"] = lookup["J7_R_Joint"]
    try:
        indices = [lookup[k] for k in names]
    except KeyError as exc:
        raise ValueError(f"无对应位置执行器的关节 {exc}") from exc
    if len(set(indices))!=len(indices):
        raise ValueError("关节名称重复")
    order = np.argsort(indices)
    vals = np.asarray(radians,dtype=float)
    if vals.ndim!=1 or not np.isfinite(vals).all():
        raise ValueError("无效关节位置")
    return np.asarray(indices)[order],vals[order]


class Motion:
    def __init__(self, sim):
        self.sim = sim
        self.arms = {side:Arm(sim,side) for side in "RL"}
        self.cancel()

    def cancel(self):
        self.track = None

    def move(self, ids, values, duration):
        sim = self.sim
        goal = checked(sim.model,ids,values)
        sim.set_demo(False)
        self.track = (sim.data.time,ids,np.array([0.,duration]),
                      np.vstack([sim.data.ctrl[ids],goal]),"smooth")

    def planned(self, ids, times, values):
        """Piecewise linear EPC setpoints at simulation offsets, without CSV lead-in."""
        sim = self.sim
        sim.set_demo(False)
        self.track = (sim.data.time,ids,np.r_[0.,times],
                      np.vstack([sim.data.ctrl[ids],values]),"linear")

    def replay(self, ids, times, values):
        sim = self.sim
        sim.set_demo(False)
        # Use a short transition before consuming the first recorded sample.
        self.track = (sim.data.time,ids,np.r_[0.,times+1.],
                      np.vstack([sim.data.ctrl[ids],values]),"lead_in")

    def update(self, t):
        if self.track is None:
            return
        start,ids,times,values,curve = self.track
        elapsed = max(0.,t-start)
        k = np.searchsorted(times,elapsed,side="right")
        if k>=len(times):
            self.sim.target[ids] = values[-1]
            self.cancel()
            return
        f = (elapsed-times[k-1])/(times[k]-times[k-1])
        if curve=="smooth" or (curve=="lead_in" and k==1):
            f = f*f*(3-2*f)
        self.sim.target[ids] = (1-f)*values[k-1]+f*values[k]


@dataclass(frozen=True)
class JointTrajectory:
    ids: np.ndarray
    times: np.ndarray
    values: np.ndarray
    source: str

    def prepare(self,sim,relative=False,interval=None):
        """Apply the current settings and pose only when Run is pressed."""
        times=self.times if interval is None else np.arange(len(self.times))*interval
        values=self.values
        if relative:
            values=sim.data.ctrl[self.ids]+(values-values[0])
        targets=np.array([checked(sim.model,self.ids,row) for row in values])
        return self.ids,times,targets


def load_trajectory(path,sim):
    """Read and map the samples without changing the simulation or starting motion."""
    with Path(path).open(encoding="utf-8-sig",newline="") as f:
        reader = csv.DictReader(f)
        keys = reader.fieldnames or []
        if len(keys)!=len(set(keys)):
            raise ValueError("CSV 列名重复")
        frames = []
        source="关节角度"
        if {"source","model","time_s","ctrl_0"}.issubset(keys):
            # Recorder captures actuator inputs in model order. Measured qpos can
            # overshoot a joint limit and includes unactuated coordinates.
            source="i-Sim 控制目标"
            model=Path(sim.spec["file"]).name
            cols=[f"ctrl_{i}" for i in range(sim.model.nu)]
            if {k for k in keys if k.startswith("ctrl_")}!=set(cols):
                raise ValueError("记录的控制轴与当前模型不一致")
            names=[sim.model.actuator(i).name for i in range(sim.model.nu)]
            # Only old i-Sim recorder exports used the original model signs.
            legacy=sim.hr and "axis_convention" not in keys
            signs=[-1 if legacy and name in REVERSED else 1 for name in names]
            if legacy:
                source="i-Sim 旧记录 · 已转换轴向"
            for r in reader:
                if not legacy and sim.hr and r["axis_convention"]!=CONVENTION:
                    raise ValueError("记录的关节轴向版本不匹配")
                if r["source"]!="sim" or r["model"]!=model:
                    raise ValueError(f"请选择与当前模型 {model} 一致的 i-Sim 记录")
                t=float(r["time_s"])
                values=[sign*float(r[k]) for sign,k in zip(signs,cols)]
                # Repeated UI updates while a collision freezes the clock.
                if frames and t==frames[-1][0] and values==frames[-1][2]:
                    continue
                frames.append((t,names,values))
        elif {"time_s","joint","q_rad"}.issubset(keys):
            for r in reader:
                t = float(r["time_s"])
                if not frames or t!=frames[-1][0]:
                    frames.append((t,[],[]))
                frames[-1][1].append(r["joint"])
                frames[-1][2].append(float(r["q_rad"]))
        else:
            cols = [k for k in keys if k.endswith("_rad")]
            if not cols or not ("time_s" in keys or {"image_sec","image_nanosec"}.issubset(keys)):
                raise ValueError("请选择 i-Sim 记录、time_s,joint,q_rad 或带时间戳的关节名_rad 列")
            for r in reader:
                t = float(r["time_s"]) if "time_s" in keys else int(r["image_sec"])+1e-9*int(r["image_nanosec"])
                frames.append((t,[c[:-4] for c in cols],[float(r[c]) for c in cols]))
    times = np.asarray([f[0] for f in frames])
    if len(times)<2 or not np.isfinite(times).all() or np.any(np.diff(times)<=0):
        raise ValueError("至少需要两个时间严格递增的完整采样帧")
    ids = None
    positions = []
    for _,names,angles in frames:
        axes,q = named_frame(sim.model,names,angles)
        if ids is None:
            ids = axes
        if not np.array_equal(ids,axes):
            raise ValueError("各帧需要相同的关节集合")
        positions.append(q)
    return JointTrajectory(ids,times-times[0],np.array(positions),source)


def read_trajectory(path,sim,relative=False,interval=None):
    return load_trajectory(path,sim).prepare(sim,relative,interval)
