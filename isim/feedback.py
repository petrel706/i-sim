"""Opt-in HR705 input. This module never sends commands to a controller."""
import json
import socket
from time import monotonic
import numpy as np
from .motion import named_frame, checked


class Feedback:
    def __init__(self, sim, cfg, relative):
        self.sim = sim
        self.relative = relative
        self.cfg = cfg
        self.session = self.axes = self.last = None
        self.seq = -1
        self.origin = sim.data.ctrl.copy()
        self.sock = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        try:
            self.sock.bind((cfg["bind"],cfg["port"]))
            self.sock.setblocking(False)
        except Exception:
            self.close()
            raise

    def decode(self, packet):
        msg = json.loads(packet)
        if not isinstance(msg,dict) or msg.get("source") not in ("ros2","sample","v3"):
            raise ValueError("数据来源不明")
        seq = msg.get("seq")
        if type(seq) is not int or seq<0 or seq<=self.seq:
            raise ValueError("帧序号重复或倒序")
        if msg.get("unit")!="rad":
            raise ValueError("仅接收弧度 rad")
        names, angles = msg.get("name"), msg.get("position")
        if not isinstance(names,list) or not isinstance(angles,list) or not all(type(v) in (int,float) for v in angles):
            raise ValueError("关节帧格式无效")
        ids,q = named_frame(self.sim.model,names,angles)
        source = msg["source"]
        if self.session is not None and (self.session!=source or not np.array_equal(self.axes,ids)):
            raise ValueError("数据源或轴组已变化，请重新开启接收")
        first = q if self.axes is None else self.first
        goal = self.origin[ids]+(q-first) if self.relative else q
        goal = checked(self.sim.model,ids,goal)
        self.axes,self.first,self.session = ids,first,source
        self.seq,self.last = seq,monotonic()
        return ids,goal

    def receive(self):
        latest = issue = None
        for _ in range(128):
            try:
                packet, addr = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            if addr[0]!=self.cfg["sender"]:
                continue
            try:
                latest = self.decode(packet)
            except (ValueError,TypeError,OverflowError,RecursionError) as exc:
                issue = str(exc)
        return latest,issue

    def close(self):
        self.sock.close()
