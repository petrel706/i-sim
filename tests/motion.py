"""Kinematics, mouse input, CSV and opt-in loopback integration tests."""
import os
import sys
import socket
from time import monotonic
if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
import numpy as np
from main import create_window
from PySide6.QtWidgets import QApplication
from PySide6.QtCore import Qt,QPoint
from PySide6.QtTest import QTest

from isim.engine import ROOT
from isim.motion import rotation,euler,read_trajectory
from tools.v3_bridge import payload


def test():
    app = QApplication([])
    w = create_window(app)
    w.cfg["joint_settings"] = None
    w.resize(1280,800)
    w.show()
    app.processEvents()
    try:
        assert w.load(w.cfg["scenes"][0])
        app.processEvents()
        w.timer.stop()
        s = w.sim
        for side,arm in s.motion.arms.items():
            pos,R = arm.pose()
            assert np.allclose(rotation(euler(R)),R)
            goal = pos+[0,0,.04]
            R2 = rotation(euler(R)+[2,-1,1])
            q = arm.solve(goal,R2)
            s.motion.move(arm.act,q,1.)
            s.step(250)
            assert np.allclose(s.data.ctrl[arm.act],(q+s.rest[arm.act])/2)
            s.step(2600)
            assert np.linalg.norm(arm.pose()[0]-goal)<.002
            assert np.linalg.norm(arm.pose()[1]-R2)<.005
            try:
                arm.solve(np.array([5.,5.,5.]))
                raise AssertionError("unreachable IK accepted")
            except ValueError:
                pass
            w.reset()
            print("PASS  IK, interpolation and simulated wrist",side)
        w.edit_pose()
        editor = w.pose
        editor.boxes[0].setValue(-15)
        editor.execute()
        assert w.running
        s.step(1800)
        assert abs(s.joint_values(10)[0]+15)<.5
        w.reset()
        editor.mode.setCurrentIndex(1)
        editor.boxes[2].setValue(editor.boxes[2].value()+40)
        editor.execute()
        assert w.running and s.motion.track is not None
        w.reset()
        w.source_dialog()
        app.processEvents()
        assert w.source.isVisible() and not w.pose.isVisible() and not app.activeModalWidget()
        w.edit_pose()
        w.canvas.refresh()
        for side in "RL":
            arm = s.motion.arms[side]
            pos,_ = arm.pose()
            center = w.canvas.wrists()[side][0].toPoint()
            QTest.mousePress(w.canvas,Qt.LeftButton,pos=center)
            QTest.mouseMove(w.canvas,center-QPoint(0,15))
            QTest.mouseRelease(w.canvas,Qt.LeftButton,pos=center-QPoint(0,15))
            assert w.running and w.canvas.drag is None
            s.step(1500)
            assert arm.pose()[0][2]>pos[2]+.02
            w.reset()
        print("PASS  joint editor, pose editor and both drag handles")
        ids,ts,points = read_trajectory(ROOT/"config/示例关节轨迹.csv",s)
        s.motion.replay(ids,ts,points)
        s.step(1001)
        assert np.allclose(s.data.ctrl[ids],points[1],atol=.002)
        w.reset()
        if "--history" in sys.argv:
            for side in ("right","left"):
                p = ROOT/f"local/hr705_{side}_arm_sdk_joint_samples.csv"
                try:
                    read_trajectory(p,s)
                    raise AssertionError("unvalidated absolute angles accepted")
                except ValueError as exc:
                    assert "超出" in str(exc)
                track = read_trajectory(p,s,True,1.)
                assert track[2].shape==(20,7)
                s.motion.replay(*track)
                s.step(10001)
                assert np.allclose(s.data.ctrl[track[0]],track[2][-1])
                w.reset()
                print("PASS  local SDK history, relative only",side)
        if "--udp" in sys.argv:
            w.cfg["feedback"]["port"]=0
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sender:
                w.listen(False)
                addr = w.feed.sock.getsockname()
                def send(seq,angle):
                    sender.sendto(payload("sample",seq,["J1_R_Joint"],[angle]),addr)
                    QTest.qWait(10)
                    w.poll_feed()
                send(5,-.1)
                assert s.data.ctrl[6]==-.1
                s.step(400)
                assert s.data.qpos[10]>-.4
                send(4,-.4)
                send(6,9)
                assert s.data.ctrl[6]==-.1 and w.feed.seq==5
                w.feed.last = monotonic()-1
                w.poll_feed()
                assert not w.running and not w.feed
                w.reset()
                w.listen(True)
                addr = w.feed.sock.getsockname()
                send(1,1.6)
                send(2,1.8)
                assert abs(s.data.ctrl[6]-s.rest[6]-.2)<1e-6
                w.reset()
                assert w.feed is None
                print("PASS  UDP loopback, range, ordering, timeout, relative and reset")
        print("PASS  HR705 motion")
    finally:
        w.close()


if __name__=="__main__":
    test()
