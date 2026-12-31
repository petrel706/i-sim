"""i-Sim simulation-only protocol. One writer, two readbacks, no hardware RPCs."""
from collections import deque
from dataclasses import asdict, dataclass, field
from ipaddress import IPv4Interface, IPv4Address
import json
import math
import os
import socket
from time import monotonic, monotonic_ns
import uuid

import mujoco as mj
import numpy as np

from .motion import checked, named_frame
from .hr705_axes import CONVENTION

PROTOCOL = 'isim.epc/1'
ROLES = ('virtual','real')
MAX_LINE = 65536


def encode(msg):
    return (json.dumps(msg,allow_nan=False,ensure_ascii=False,separators=(',',':'))+'\n').encode()


@dataclass
class Peer:
    sock: socket.socket
    allowed: tuple
    role: str = ''
    seq: int = -1
    last: float = field(default_factory=monotonic)
    incoming: bytes = b''
    outgoing: bytes = b''
    first_frame: int = 0


def finite(v):
    return type(v) in (int,float) and math.isfinite(v)


def apply_motion(s,msg):
    names=msg.get('names')
    if msg.get('unit')!='rad' or not isinstance(names,list) or not 1<=len(names)<=20:
        raise ValueError('需要 1–20 个具名关节，单位 rad')
    def goal(values):
        if not isinstance(values,list) or not all(finite(q) for q in values):
            raise ValueError('角度应为有限数字数组')
        ids,q=named_frame(s.model,names,values)
        return ids,checked(s.model,ids,q)
    if msg['op']=='set':
        ids,q=goal(msg.get('q'))
        s.motion.cancel()
        s.target[ids]=q
    else:
        points=msg.get('points')
        if not isinstance(points,list) or not 1<=len(points)<=256:
            raise ValueError('轨迹需要 1–256 个点')
        times,positions=[],[]
        for point in points:
            if not isinstance(point,dict):
                raise ValueError('轨迹点格式错误')
            t=point.get('t')
            if not finite(t) or t-(times[-1] if times else 0)<s.model.opt.timestep-1e-10 or t>60:
                raise ValueError('轨迹时间须递增，点间隔至少 1 ms，末点不超过 60 s')
            ids,q=goal(point.get('q'))
            times.append(t)
            positions.append(q)
        s.hold()
        s.motion.planned(ids,times,positions)


class Bridge:
    session='bridge'

    def __init__(self,sim,cfg,owner='virtual',lan=False,record=None):
        if not sim.collision or owner not in ROLES:
            raise ValueError('请先加载 HR705 碰撞联调场景并选择主控')
        self.sim,self.owner=sim,owner
        self.timeout=float(cfg['timeout_s'])
        if not .25<=self.timeout<=10:
            raise ValueError('超时应为 0.25–10 秒')
        self.run_id=uuid.uuid4().hex
        self.frame=0
        self.clock=deque(maxlen=512)
        self.minimum=1
        self.peers=[]
        self.listeners=[]
        self.events=deque(maxlen=80)
        self.record=None
        self.last_command=None
        self.hit_frame=0
        self.moving=False
        self.port=int(cfg['port'])
        endpoints=[('127.0.0.1','127.0.0.1',('virtual',) if lan else ROLES)]
        if lan:
            net=IPv4Interface(f"{cfg['bind']}/{int(cfg['prefix'])}")
            epc=IPv4Address(cfg['peer'])
            if (net.ip==epc or epc not in net.network or any(
                    addr.is_loopback or addr.is_unspecified or addr.is_multicast or
                    addr in (net.network.network_address,net.network.broadcast_address)
                    for addr in (net.ip,epc))):
                raise ValueError('请填入同一网段内两个不同的有效 IPv4 主机地址')
            endpoints.append((str(net.ip),str(epc),('real',)))
        try:
            for local,source,roles in endpoints:
                sock=socket.socket(socket.AF_INET,socket.SOCK_STREAM)
                self.listeners.append((sock,source,roles))
                if os.name!="nt":
                    sock.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
                sock.setblocking(False)
                sock.bind((local,self.port))
                self.port=sock.getsockname()[1]
                sock.listen(4)
            if record:
                self.record=open(record,'xb')
                if sim.workcell:
                    self.record.write(encode(dict(type="workcell",run_id=self.run_id,
                        objects=[dict(asdict(o),obstacle=o.geom) for o in sim.workcell.items])))
        except Exception:
            self.close()
            raise
        self.names=[sim.model.actuator(i).name for i in range(sim.model.nu)]
        joint_ids=sim.model.actuator_trnid[:,0]
        self.q=sim.model.jnt_qposadr[joint_ids]
        self.v=sim.model.jnt_dofadr[joint_ids]
        self.stop()

    @property
    def roles(self):
        return [p.role for p in self.peers if p.role]

    def stop(self):
        self.sim.hold()
        self.moving=False
        self.minimum=self.frame+1

    def ack(self,event,local=True):
        hit=self.sim.collision
        if type(event)!=int or event!=hit.event or not hit.pending:
            raise ValueError('碰撞事件编号无效')
        if self.record and local:
            self.record.write(encode(dict(type="local_ack",run_id=self.run_id,event=event,sim_s=self.sim.data.time)))
        hit.pending=False
        self.stop()
        self.events.append((f'已确认仿真碰撞 #{event}，等待新指令',False))

    def drop(self,p,reason):
        self.peers.remove(p)
        p.sock.close()
        if p.role==self.owner:
            self.stop()
        if p.role:
            self.events.append((f'{p.role} {reason}',True))

    def close(self):
        for p in list(self.peers):
            self.drop(p,'断开')
        for sock,_,_ in self.listeners:
            sock.close()
        if self.record:
            try:
                self.record.close()
            except OSError as exc:
                self.events.append((str(exc),True))
        self.listeners.clear()

    def accept(self):
        for listener,ip,roles in self.listeners:
            try:
                sock,addr=listener.accept()
            except BlockingIOError:
                continue
            if addr[0]!=ip or len(self.peers)>=6:
                sock.close()
                continue
            sock.setblocking(False)
            sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            self.peers.append(Peer(sock,roles))

    def handle(self,p,msg):
        if not isinstance(msg,dict):
            raise ValueError('消息应为对象')
        if not p.role:
            role=msg.get('role')
            if msg.get('protocol')!=PROTOCOL or role not in p.allowed or role in self.roles:
                raise ConnectionError('角色或版本冲突')
            p.role=role
            p.first_frame=self.frame+1
            self.events.append((f'{role} 接入仿真',False))
            return
        op=msg.get('op')
        frame=msg.get('frame')
        if msg.get('run_id')!=self.run_id or type(frame)!=int or frame<p.first_frame:
            raise ValueError('会话或反馈帧不匹配')
        stamp=next((t for k,t in reversed(self.clock) if k==frame),None)
        if stamp is None or monotonic()-stamp>self.timeout:
            raise ValueError('引用的反馈帧已过期')
        if op=='ping':
            p.last=monotonic()
            return
        if p.role!=self.owner:
            raise ValueError('当前为观察端')
        seq=msg.get('seq')
        if type(seq)!=int or not p.seq<seq<2**63 or frame<self.minimum:
            raise ValueError('重复、倒序或已失效的指令')
        if op=='ack':
            if frame<self.hit_frame:
                raise ValueError('请用碰撞后的反馈帧确认')
            self.ack(msg.get('event'),local=False)
        elif op=='stop':
            self.stop()
        elif op in ('set','path'):
            if self.sim.collision.pending:
                raise ValueError('碰撞待确认')
            apply_motion(self.sim,msg)
            self.moving=True
        else:
            raise ValueError('未知操作')
        p.seq=seq
        p.last=monotonic()
        self.last_command=dict(role=p.role,seq=seq,op=op,sim_s=self.sim.data.time,rx_ns=monotonic_ns(),
                               ref_frame=frame,ref_age_ms=round((monotonic()-stamp)*1000,3))
        if self.record:
            self.record.write(encode(dict(type='command',role=p.role,rx_ns=self.last_command['rx_ns'],packet=msg)))
        p.outgoing+=encode(dict(type='accepted',seq=seq))

    def poll(self):
        self.accept()
        for p in list(self.peers):
            if monotonic()-p.last>self.timeout:
                self.drop(p,'心跳超时')
                continue
            try:
                try:
                    buf=p.sock.recv(MAX_LINE)
                    if not buf:
                        raise ConnectionError('连接关闭')
                    p.incoming+=buf
                except BlockingIOError:
                    pass
                if len(p.incoming)>2*MAX_LINE:
                    raise ConnectionError('接收队列超限')
                for _ in range(16):
                    line,sep,rest=p.incoming.partition(b'\n')
                    if len(line)>MAX_LINE:
                        raise ConnectionError('单帧过长')
                    if not sep:
                        break
                    p.incoming=rest
                    try:
                        command=json.loads(line)
                        self.handle(p,command)
                        if command.get('op') in ('path','set','stop','ack'):
                            break
                    except (TypeError,ValueError,RecursionError,OverflowError) as exc:
                        if not p.role:
                            raise ConnectionError('握手格式错误') from exc
                        msg=str(exc)[:160]
                        p.outgoing+=encode(dict(type='rejected',reason=msg))
                        self.events.append(('拒收 · '+msg,True))
            except OSError as exc:
                self.drop(p,str(exc))

    def state(self):
        s=self.sim
        d=s.data
        wrists={}
        for side,arm in s.motion.arms.items():
            xyz,R=arm.pose()
            quat=np.empty(4)
            mj.mju_mat2Quat(quat,R.ravel())
            wrists[side]=dict(xyz_m=xyz.tolist(),quat_wxyz=quat.tolist())
        return dict(type='state',protocol=PROTOCOL,source='sim',axis_convention=CONVENTION,run_id=self.run_id,frame=self.frame,
                    sim_s=d.time,tx_ns=monotonic_ns(),owner=self.owner,connected=self.roles,
                    running=self.moving,command=self.last_command,names=self.names,
                    position_rad=d.qpos[self.q].tolist(),velocity_rad_s=d.qvel[self.v].tolist(),
                    target_rad=s.target.tolist(),ctrl_rad=d.ctrl.tolist(),
                    actuator_Nm=d.qfrc_actuator[self.v].tolist(),wrists=wrists,
                    collision=s.collision.feedback())

    def publish(self):
        if self.sim.collision.pending:
            if self.moving:
                self.hit_frame=self.frame+1
            self.moving=False
        self.frame+=1
        self.clock.append((self.frame,monotonic()))
        wire=encode(self.state())
        if self.record:
            self.record.write(wire)
            if self.sim.collision.pending:
                self.record.flush()
        for p in list(self.peers):
            if not p.role:
                continue
            p.outgoing+=wire
            if len(p.outgoing)>256*1024:
                self.drop(p,'反馈积压')
                continue
            try:
                p.outgoing=p.outgoing[p.sock.send(p.outgoing):]
            except BlockingIOError:
                pass
            except OSError as exc:
                self.drop(p,str(exc))
