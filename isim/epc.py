"""Read-only HRC-SI adapter. Only the UI thread touches MuJoCo."""
from dataclasses import dataclass
from importlib import import_module
from ipaddress import IPv4Address
import json
import math
import socket
import re
from queue import Queue, Empty
import threading
from time import monotonic

import mujoco as mj
import numpy as np

from .motion import named_frame, checked

GROUPS = {
    0: ("L1_Joint", "L2_Joint", "L3_Joint", "W1_Joint"),
    1: tuple(f"J{i}_R_Joint" for i in range(1,8)),
    2: tuple(f"J{i}_L_Joint" for i in range(1,8)),
    3: ("H1_Joint", "H2_Joint"),
}
# A001/002/004/006/008/010/012/014/015/017, plus A142 below.
READS = ("getGpState", "getGpRobotName", "getEn", "getOpMode", "getRatio",
         "getToolNum", "getWorkNum", "getLocData", "getJntData", "getJogCoord")


# Optional, explicit single reads. Never poll arbitrary registers on connect.
QUERIES = {
    "getDin": ("io","Io","数字输入 DI",199),
    "getDout": ("io","Io","数字输出 DO",199),
    "getR": ("var","Var","实数 R",199),
    "getIR": ("var","Var","整数 IR",199),
    "getSR": ("var","Var","字符串 SR",99),
    "getUT": ("var","Var","工具坐标 UT",15),
    "getUF": ("var","Var","工件坐标 UF",15),
    "nfsGetState": ("task","Task","队列状态",None),
}


def query_args(method, value, group):
    maximum = QUERIES[method][3]
    if maximum is None:
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,64}",value):
            raise ValueError("队列名仅支持 1–64 个英文字母、数字、点、下划线或短横线")
        return (value,)
    if not re.fullmatch(r"[0-9]{1,3}",value) or int(value)>maximum:
        raise ValueError(f"索引范围为 0–{maximum}")
    return (group,int(value)) if method in ("getUT","getUF") else (int(value),)


def vector(raw):
    # A014/A015 sometimes return a second JSON-encoded array.
    if isinstance(raw,str):
        raw = json.loads(raw)
    if not isinstance(raw,list) or not 1 <= len(raw) <= 9 or not all(
            type(v) in (int,float) and math.isfinite(v) for v in raw):
        raise ValueError("反馈必须为 1 至 9 个有限数值")
    return tuple(raw)


def modules(package):
    if package not in ("auto","check_sdk","hrcsi"):
        raise ValueError("未知 EPC SDK")
    for name in (("check_sdk","hrcsi") if package=="auto" else (package,)):
        try:
            return name, import_module(name+".mot").Mot, import_module(name+".sys").Sys
        except ModuleNotFoundError as exc:
            if exc.name!=name:
                raise ImportError(f"{name} 缺少依赖 {exc.name}") from exc
    raise ImportError("缺少 check_sdk 或 hrcsi，请按 docs/EPC接入.md 安装")


class ReadClient:
    """SDK syncSendMessage contract, with a strict allowlist and one outstanding RPC."""
    def __init__(self, cfg, groups, sample=False):
        self.sample = sample
        self.timeout = float(cfg["timeout_s"])
        self.address = str(IPv4Address(cfg["ip"])), int(cfg["port"])
        if not 1<=self.address[1]<=65535 or not .25<=self.timeout<=10:
            raise ValueError("端口应为 1–65535，超时应为 0.25–10 秒")
        self.allowed = {f"rob.mot.{method}({g})":(method,g) for g in groups for method in READS}
        self.allowed["rob.sys.getVersion()"] = ("getVersion",None)
        self.seq = 0
        self.sock = None
        self.start = monotonic()
        self.closed = threading.Event()

    def open(self):
        if not self.sample:
            self.sock = socket.socket(socket.AF_INET,socket.SOCK_STREAM)
            self.sock.settimeout(self.timeout)
            if not self.closed.is_set():
                self.sock.connect(self.address)

    def close(self):
        self.closed.set()
        sock = self.sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def syncSendMessage(self, command):
        if command not in self.allowed:
            raise PermissionError("EPC 仅支持指定的读取方法")
        if self.closed.is_set():
            raise ConnectionError("已取消连接")
        if self.sample:
            return self.simulate(*self.allowed[command])
        self.seq += 1
        deadline = monotonic()+self.timeout
        self.sock.settimeout(self.timeout)
        self.sock.sendall(f"#{self.seq}:{command}%".encode("ascii"))
        buf = bytearray()
        while b"$" not in buf:
            remaining = deadline-monotonic()
            if remaining<=0:
                raise TimeoutError("等待 EPC 回复超时")
            self.sock.settimeout(remaining)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("EPC 已断开")
            buf.extend(chunk)
            if len(buf)>65536:
                raise ValueError("EPC 回复过长")
        prefix = f"^{self.seq}:".encode("ascii")
        if not buf.startswith(prefix) or buf.index(b"$")!=len(buf)-1:
            raise ValueError("EPC 帧格式或序号错误，请核对端口")
        body = buf[len(prefix):-1].decode("utf-8")
        if body=="#CMD_NO_EXIST#":
            raise NotImplementedError(f"控制器不支持 {command}")
        return body

    def simulate(self, method, group):
        if method in QUERIES:
            return json.dumps({"getDin":1,"getDout":0,"getR":.125,"getIR":3,
                               "getSR":"EPC SIM","getUT":[0.]*6,"getUF":[0.]*6,
                               "nfsGetState":2}[method])
        if method=="getJntData":
            pose = [0.]*9
            t = monotonic()-self.start
            if group in (1,2):
                pose[:4] = [27.5-18*math.sin(1.5*t),
                            (1 if group==1 else -1)*(55.-10*math.sin(t)),-90.,-65.]
            elif group==3:
                pose[0] = 12*math.sin(t)
            else:
                pose[0] = 3*math.sin(t)
            return json.dumps(json.dumps(pose))
        return json.dumps({"getVersion":"SIMULATED","getGpRobotName":"HR705",
                           "getGpState":1,"getEn":1,"getOpMode":0,"getRatio":20,
                           "getToolNum":-1,"getWorkNum":-1,"getJogCoord":0,
                           "getLocData":json.dumps([0.]*9)}[method])


@dataclass(frozen=True)
class Snapshot:
    timestamp: float
    version: str
    sdk: str
    info: dict
    angles: dict


class Reader:
    def __init__(self, cfg, groups, sample=False):
        self.cfg = cfg.copy()
        self.groups = tuple(groups)
        if not self.groups or any(type(g)!=int or g not in GROUPS for g in self.groups):
            raise ValueError("无效的 HR705 轴组")
        self.client = ReadClient(cfg,self.groups,sample)
        self.sample = sample
        self.latest = self.error = None
        self.period = 1/float(cfg["hz"])
        if not .05<=self.period<=.5 or self.period>=self.client.timeout:
            raise ValueError("采样频率应在 2–20 Hz 且采样周期短于超时")
        self.requests = Queue(maxsize=1)
        self.result = None
        self.thread = threading.Thread(target=self.run,name="i-Sim EPC",daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.client.close()
        self.thread.join(.15)

    def request(self, method, text, group):
        if method not in QUERIES or group not in self.groups:
            raise ValueError("请确认查询类型和已连接轴组")
        args = query_args(method,text.strip(),group)
        self.result = None
        self.requests.put_nowait((method,args))

    def query_once(self,sdk):
        try:
            method,args = self.requests.get_nowait()
        except Empty:
            return
        module,cls,_,_ = QUERIES[method]
        command = f"rob.{module}.{method}(" + ", ".join(map(json.dumps,args)) + ")"
        self.client.allowed[command] = (method,None)
        try:
            api = getattr(import_module(f"{sdk}.{module}"),cls)(self.client)
            value = getattr(api,method)(*args)
            if method in ("getUT","getUF"):
                value = vector(value)
                if len(value)!=6:
                    raise ValueError("应为 6 个坐标值")
            self.result = f"{command.removeprefix('rob.')}   →   {value}"
        except (ImportError,AttributeError,NotImplementedError,ValueError,TypeError) as exc:
            self.result = f"读取失败 · {exc}"
        finally:
            del self.client.allowed[command]

    def run(self):
        try:
            sdk, Mot, Sys = modules(self.cfg["sdk"])
            mot = Mot(self.client)
            self.client.open()
            version = Sys(self.client).getVersion()
            if not isinstance(version,str) or not version.strip():
                raise ValueError("EPC 固件版本无效")
            refresh = 0.
            while not self.client.closed.is_set():
                start = monotonic()
                if start>=refresh:
                    info = {}
                    for g in self.groups:
                        row = {}
                        for method in READS:
                            if method=="getJntData":
                                continue
                            try:
                                value = getattr(mot,method)(g)
                                if method=="getLocData":
                                    value = vector(value)
                                elif method=="getGpRobotName":
                                    if not isinstance(value,str) or not value.strip():
                                        raise ValueError("机型名称无效")
                                elif type(value)!=int:
                                    raise ValueError("状态类型不符")
                            except (NotImplementedError,ValueError,TypeError):
                                if method in ("getGpRobotName","getGpState"):
                                    raise
                                value = None
                            row[method] = value
                        info[g] = row
                    refresh = monotonic()+1
                timestamp = monotonic()
                angles = {g:vector(mot.getJntData(g)) for g in self.groups}
                if monotonic()-timestamp>=self.client.timeout:
                    raise TimeoutError("整帧关节读取超时")
                self.latest = Snapshot(timestamp,version,sdk,info,angles)
                self.query_once(sdk)
                self.client.closed.wait(max(0.,self.period-(monotonic()-start)))
        except Exception as exc:
            if not self.client.closed.is_set():
                self.error = f"EPC 读取失败 · {exc}"
        finally:
            self.client.close()

    def snapshot(self):
        if self.error:
            raise ConnectionError(self.error)
        snap = self.latest
        if snap and monotonic()-snap.timestamp>=self.client.timeout:
            raise TimeoutError("EPC 反馈超时")
        return snap

    def joints(self,snap):
        names, values = [], []
        for g in self.groups:
            info = snap.info[g]
            model = info["getGpRobotName"].strip().upper()
            alias = self.cfg.get("group_names",{}).get(str(g))
            if model!=alias and not re.search(r"(?<![A-Z0-9])HR705(?![0-9])",model) and model not in self.cfg.get("verified_names",[]):
                raise ValueError(f"轴组 {g} 机型 {model} 未映射至 HR705，仅可监视")
            if info["getGpState"] not in (0,1,2):
                raise ValueError(f"轴组 {g} 状态码 {info['getGpState']}，仅可监视")
            count = len(GROUPS[g])
            raw = snap.angles[g]
            if len(raw) not in (count,9):
                raise ValueError(f"轴组 {g} 需要 {count} 轴或 9 槽反馈，实际 {len(raw)} 项")
            names.extend(GROUPS[g])
            values.extend(raw[:count])
        if self.sample or self.cfg["unit"]=="deg":
            values = np.radians(values)
        elif self.cfg["unit"]!="rad":
            raise ValueError("关节单位应为 deg 或 rad")
        return names,values


class EpcFeed:
    """Keep the preview session alive when the user switches to follow mode."""
    def __init__(self, sim, reader, relative):
        self.reader = reader
        self.sim = sim
        self.cfg = reader.cfg
        self.session = "epc_sample" if reader.sample else "epc"
        self.last = None
        self.relative = relative
        self.origin = sim.data.ctrl.copy()
        snap = reader.snapshot()
        if snap is None:
            raise ValueError("尚未收到 EPC 数据")
        self.models = tuple(row["getGpRobotName"] for row in snap.info.values())
        ids,self.first = named_frame(sim.model,*reader.joints(snap))
        self.groups = {g:named_frame(sim.model,GROUPS[g],[0.]*len(GROUPS[g]))[0]
                       for g in reader.groups}
        self.local = set()
        if not relative:
            checked(sim.model,ids,self.first)

    def latest_goal(self):
        snap = self.reader.snapshot()
        if snap is None:
            raise ConnectionError("尚未收到 EPC 数据")
        try:
            if self.models!=tuple(row["getGpRobotName"] for row in snap.info.values()):
                raise ValueError("机型变化，请重新核对轴组")
            ids,q = named_frame(self.sim.model,*self.reader.joints(snap))
            goal = self.origin[ids]+(q-self.first) if self.relative else q
            goal = checked(self.sim.model,ids,goal)
        except (ValueError,OverflowError) as exc:
            raise ConnectionError(f"EPC 已暂停 · {exc}") from exc
        return snap.timestamp,ids,goal

    def align(self):
        """Copy the first absolute frame once. Do not step, send commands or touch other axes."""
        s=self.sim
        if s.collision and s.collision.pending:
            raise ValueError("请先确认仿真碰撞")
        stamp,ids,goal=self.latest_goal()
        if not self.relative:
            m=s.model
            joints=m.actuator_trnid[ids,0]
            q,v=m.jnt_qposadr[joints],m.jnt_dofadr[joints]
            probe=mj.MjData(m)
            mj.mj_copyData(probe,m,s.data)
            probe.qpos[q]=goal
            probe.qvel[v]=0.
            probe.qacc_warmstart[v]=0.
            probe.ctrl[ids]=goal
            mj.mj_forward(m,probe)
            if s.workcell:
                s.workcell.check(probe)
            mj.mj_copyData(s.data,m,probe)
        s.target[ids]=goal
        self.last=stamp

    def take_over(self,ids):
        axes=set(ids)
        added={g for g,group in self.groups.items() if axes.intersection(group)}-self.local
        self.local.update(added)
        return added

    def resume(self,group):
        _,ids,goal=self.latest_goal()
        selected=self.groups[group]
        if self.sim.motion.track is not None and np.intersect1d(self.sim.motion.track[1],selected).size:
            self.sim.motion.cancel()
        self.local.discard(group)
        self.sim.target[selected]=goal[np.isin(ids,selected)]

    def receive(self):
        stamp,ids,goal=self.latest_goal()
        if self.last==stamp:
            return None,None
        self.last=stamp
        if self.local:
            keep=~np.isin(ids,np.concatenate([self.groups[g] for g in self.local]))
            ids,goal=ids[keep],goal[keep]
        return (ids,goal),None

    def close(self):
        self.reader.close()
