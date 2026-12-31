"""Local simulation and offscreen rendering. All calls belong to the UI thread."""
import csv
from datetime import datetime
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from .motion import Motion
from .hr705_axes import CONVENTION
from .contact import Collision
from . import scene

ROOT = Path(__file__).resolve().parents[1]


def config():
    cfg = json.loads((ROOT / "config/app.json").read_text(encoding="utf-8"))
    if not 1 <= cfg["fps"] <= 120:
        raise ValueError("fps 应在 1 到 120 之间")
    for name in ("max_render_width", "max_render_height"):
        if not 240 <= cfg[name] <= 4096:
            raise ValueError(f"{name} 应在 240 到 4096 之间")
    if cfg["initial"] not in [s["id"] for s in cfg["scenes"]]:
        raise ValueError("initial 不在场景列表内")
    return cfg


def output_file(cfg, ext):
    folder = ROOT / cfg["output"]
    folder.mkdir(exist_ok=True, parents=True)
    return folder / f"sim_{datetime.now():%Y%m%d_%H%M%S_%f}.{ext}"


class Simulation:
    def __init__(self, spec, layout=None):
        self.spec = spec
        path = ROOT / spec["file"]
        self.workcell = None
        if spec["id"]=="hr705_epc":
            items=scene.defaults() if layout is None else layout
            m=mj.MjModel.from_xml_string(scene.xml(items))
            self.workcell=scene.Workcell(m,items)
        else:
            m=mj.MjModel.from_xml_path(str(path))
        self.model=m
        self.data = mj.MjData(m)
        self.cam = mj.MjvCamera()
        self.opt = mj.MjvOption()
        self.joints = [i for i in range(m.njnt) if int(m.jnt_type[i]) in
                       (int(mj.mjtJoint.mjJNT_HINGE), int(mj.mjtJoint.mjJNT_SLIDE))]
        self.station = spec.get("station")
        self.cad = spec["id"] in ("hr705_cad","hr705_epc")
        self.collision = Collision(m) if spec["id"]=="hr705_epc" else None
        self.hr = spec["id"] == "hr705" or self.cad or bool(self.station)
        if self.cad:
            self.max_step = m.actuator_user[:,0] * m.opt.timestep
        if self.hr:
            self.demo_ids = [m.actuator(k+"_Joint").id for k in ("J1_R","J1_L","J2_R","J2_L","H1")]
            prefix = ("J1_R","J2_R","J3_R","J4_R","J5_R","J6_R","J7_R",
                      "J1_L","J2_L","J3_L","J4_L","J5_L","J6_L","J7_L")
            self.joints.sort(key=lambda i: 0 if m.joint(i).name.startswith(prefix) else 1)
        self.motion = Motion(self) if self.hr else None
        self.reset()
        self.home_camera()

    def home_camera(self):
        mj.mjv_defaultFreeCamera(self.model, self.cam)
        if "distance" in self.spec:
            self.cam.distance = self.spec["distance"]

        if self.station:
            self.cam.lookat[:] = [.36, 0, .83]
            self.cam.elevation = -23

    def reset(self):
        m, d = self.model, self.data
        if "home" in self.spec:
            mj.mj_resetDataKeyframe(m, d, m.key(self.spec["home"]).id)
        else:
            mj.mj_resetData(m, d)
        if self.collision:
            self.collision.reset()
        if self.motion:
            self.motion.cancel()
        if self.hr:
            np.clip(d.ctrl,*m.actuator_ctrlrange.T,out=d.ctrl)
        self.rest = d.ctrl.copy()
        # CAD separates operator targets from rate-limited actuator inputs.
        self.target = d.ctrl.copy() if self.cad else d.ctrl
        self.demo = False
        mj.mj_forward(m, d)

    def set_demo(self, enabled):
        self.demo = enabled and self.hr
        if self.demo:
            self.motion.cancel()
            self.start = self.data.time
            self.target[:] = self.rest

    def _demo_target(self, time):
        t = (time - self.start) * 1.6
        shoulder = -.45*math.sin(t)
        lift = .35*(1-math.cos(t))
        # Preserve the demonstration's physical path in the revised right-arm basis.
        delta = (-shoulder, shoulder if self.cad else -shoulder, -lift, lift, .48*math.sin(t/2))
        bounds = self.model.actuator_ctrlrange[self.demo_ids]
        self.target[self.demo_ids] = np.clip(self.rest[self.demo_ids] + delta,*bounds.T)

    def hold(self):
        self.demo = False
        self.motion.cancel()
        self.target[:] = self.data.ctrl

    def step(self, count=1):
        if self.collision and self.collision.pending:
            self.hold()
            return
        m, d = self.model, self.data
        if self.cad or (self.motion and self.motion.track is not None):
            for _ in range(count):
                if self.demo:
                    self._demo_target(d.time+m.opt.timestep)
                elif self.motion.track is not None:
                    self.motion.update(d.time+m.opt.timestep)
                if self.cad:
                    d.ctrl[:] += np.clip(self.target-d.ctrl,-self.max_step,self.max_step)
                mj.mj_step(m,d)
                if self.collision:
                    # Match the force, position and timestamp at the end of this physics step.
                    mj.mj_forward(m,d)
                    self.collision.sample(m,d)
                    if self.collision.pending:
                        self.hold()
                        break
        else:
            if self.demo:
                self._demo_target(d.time)
            mj.mj_step(m, d, nstep=count)
        if self.station:
            # Visual fixture preview only. No inferred grasp or contact result.
            p = d.mocap_pos[0]
            if self.station == "conveyor":
                p[1] = -.69 + 1.38 * (d.time % 6) / 6
            else:
                fraction = .5 * (1 - math.cos(d.time * math.pi / 3))
                p[2] = (1.17 - .201*fraction if self.station == "assembly"
                        else 1.13 - .190*fraction)
        mj.mj_forward(m, d)
        if not np.isfinite(d.qpos).all() or np.any(d.warning.number):
            raise RuntimeError("仿真产生警告，请复位并检查模型与控制量")

    def joint_name(self, i):
        return self.model.joint(i).name or f"关节 {i+1}"

    def joint_values(self, i):
        m, d = self.model, self.data
        q, v = d.qpos[m.jnt_qposadr[i]], d.qvel[m.jnt_dofadr[i]]
        if m.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE:
            return math.degrees(q), math.degrees(v), "°"
        return q, v, "m"


class View:
    """Dynamic viewport in one private OpenGL context per loaded model."""
    def __init__(self, sim, cfg):
        self.sim = sim
        self.w, self.h = cfg["max_render_width"], cfg["max_render_height"]
        m = sim.model
        m.vis.global_.offwidth, m.vis.global_.offheight = self.w, self.h
        self.scene = mj.MjvScene(m, maxgeom=max(10000, m.ngeom*2))
        self.gl = mj.GLContext(self.w, self.h)
        self.ctx = None
        try:
            self.gl.make_current()
            self.ctx = mj.MjrContext(m, mj.mjtFontScale.mjFONTSCALE_100)
            mj.mjr_setBuffer(mj.mjtFramebuffer.mjFB_OFFSCREEN, self.ctx)
        except Exception:
            self.close()
            raise

    def render(self, width, height):
        scale = min(1, self.w / max(width, 1), self.h / max(height, 1))
        w, h = max(1, round(width*scale)), max(1, round(height*scale))
        self.gl.make_current()
        s = self.sim
        mj.mjv_updateScene(s.model, s.data, s.opt, None, s.cam, mj.mjtCatBit.mjCAT_ALL, self.scene)
        rect = mj.MjrRect(0, 0, w, h)
        mj.mjr_render(rect, self.scene, self.ctx)
        pixels = np.empty((h,w,3), dtype=np.uint8)
        mj.mjr_readPixels(pixels, None, rect, self.ctx)
        return pixels[::-1].copy()

    def close(self):
        if self.gl:
            self.gl.make_current()
            if self.ctx:
                self.ctx.free()
            self.gl.free()
            self.gl = None


class Recorder:
    """One sampled row per displayed simulation update, not per solver step."""
    def __init__(self, cfg, sim):
        self.path = output_file(cfg, "csv")
        self.file = self.path.open("x", encoding="utf-8-sig", newline="")
        self.writer = csv.writer(self.file)
        m = sim.model
        self.name = Path(sim.spec["file"]).name
        headers = ["source", "model", "time_s", "contacts"]
        for group, length in (("qpos",m.nq), ("qvel",m.nv), ("ctrl",m.nu)):
            headers.extend(f"{group}_{i}" for i in range(length))
        self.convention = [CONVENTION] if sim.hr else []
        if self.convention:
            headers.append("axis_convention")
        self.writer.writerow(headers)
        self.append(sim.data)

    def append(self, d):
        self.writer.writerow(["sim", self.name, f"{d.time:.9f}", d.ncon, *d.qpos, *d.qvel, *d.ctrl, *self.convention])

    def close(self):
        self.file.close()
