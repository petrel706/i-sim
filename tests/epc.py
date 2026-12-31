"""Local only. --tcp exercises a loopback server, never the configured EPC."""
from dataclasses import replace
from collections import Counter
import re
import json
import os
import sys
import socket
import threading
from time import monotonic, sleep
from unittest.mock import patch
import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
from main import create_window, QApplication
from isim.engine import ROOT
from isim.epc import EpcFeed, ReadClient, Reader, vector, QUERIES, modules


def until(check, seconds=4):
    end = monotonic()+seconds
    while not check():
        QApplication.processEvents()
        assert monotonic()<end, "timeout"
        sleep(.01)


def rejects(fn, errors=(ValueError,)):
    try:
        fn()
    except errors:
        return
    raise AssertionError("bad input accepted")


def follow_test(win):
    # Use the real widget and deterministic SDK snapshots. No socket is allowed.
    win.reset()
    win.epc_dialog()
    dlg=win.source.epc
    assert dlg.mode.currentData() is False
    dlg.sample.click()
    until(dlg.follow.isEnabled)
    reader=dlg.reader
    reader.close()
    ref=reader.latest
    def frame(right,left):
        angles={1:[right,52.,-90.,-65.,0.,0.,0.,0.,0.],
                2:[left,-55.,-90.,-65.,0.,0.,0.,0.,0.]}
        reader.latest=replace(ref,timestamp=monotonic(),angles=angles)

    s,p=win.sim,win.pose
    right,left=s.motion.arms["R"],s.motion.arms["L"]
    before=s.data.qpos.copy()
    s.data.qvel[right.v]=.1
    frame(20.,19.)
    dlg.update_preview()
    np.testing.assert_array_equal(before,s.data.qpos)
    dlg.follow.click()
    feed=win.feed
    assert isinstance(feed,EpcFeed) and win.running and not feed.relative
    assert s.data.time==0 and not s.data.qvel[right.v].any()
    np.testing.assert_array_equal(s.data.qpos[:10],before[:10])
    for group,arm in [(1,right),(2,left)]:
        expected=np.radians(reader.latest.angles[group][:7])
        for actual in (s.data.qpos[arm.q],s.data.ctrl[arm.act],s.target[arm.act]):
            np.testing.assert_allclose(actual,expected)
    win.edit_pose()
    QApplication.processEvents()
    assert p.follow_row.isVisible() and not p.send_real_btn.isEnabled()
    assert not p.resume_btn.isEnabled()
    p.sliders[0].setValue(16000)
    assert win.feed is feed and feed.local=={1} and p.resume_btn.isEnabled()
    frame(28.,28.)
    win.poll_feed()
    s.step(80)
    np.testing.assert_allclose(np.degrees(s.target[[right.act[0],left.act[0]]]),[16,28])
    assert win.feed is feed and win.running
    if "--preview" in sys.argv:
        win.refresh()
        QApplication.processEvents()
        assert win.grab().save(str(ROOT/"docs/EPC跟随调姿.png"))
    p.live.setChecked(False)
    p.boxes[1].setValue(50)
    p.move_btn.click()
    frame(29.,27.)
    win.poll_feed()
    s.step(1600)
    np.testing.assert_allclose(np.degrees(s.target[right.act[:2]]),[16,50],atol=.01)
    assert feed.local=={1} and np.isclose(np.degrees(s.target[left.act[0]]),27.)
    frame(23.,21.)
    p.resume_btn.click()
    assert not feed.local and win.feed is feed
    win.poll_feed()
    np.testing.assert_allclose(np.degrees(s.target[[right.act[0],left.act[0]]]),[23,21])
    p.side.setCurrentIndex(1)
    p.mode.setCurrentIndex(1)
    p.boxes[2].setValue(p.boxes[2].value()+5)
    p.move_btn.click()
    assert win.feed is feed and feed.local=={2} and s.motion.track is not None,p.message.text()
    p.resume_btn.click()
    assert not feed.local and s.motion.track is None
    win.move_wrist("R",right.pose()[0]+[0,0,.005],None)
    assert feed.local=={1} and win.feed is feed
    reader.latest=replace(ref,timestamp=monotonic()-10)
    win.poll_feed()
    assert not win.running and win.feed is None and p.follow_row.isHidden()
    p.live.setChecked(True)
    p.mode.setCurrentIndex(0)
    win.reset()
    print("PASS  exact dual-arm alignment, slider and IK takeover, uninterrupted opposite arm, resume, stale disconnect")


def tcp_test(win):
    received = []
    with socket.socket() as server:
        server.bind(("127.0.0.1",0))
        server.settimeout(3)
        server.listen()
        cfg = dict(win.cfg["epc"],ip="127.0.0.1",port=server.getsockname()[1],timeout_s=.55)
        mock = ReadClient(cfg,(1,),True)
        def send():
            conn,_ = server.accept()
            with conn:
                conn.settimeout(3)
                calls=0
                while True:
                    packet = b""
                    while not packet.endswith(b"%"):
                        chunk = conn.recv(1024)
                        if not chunk:
                            return
                        packet += chunk
                    num,method = packet[1:-1].decode().split(":")
                    received.append(method)
                    assert packet.startswith(b"#") and method in mock.allowed
                    body=mock.syncSendMessage(method)
                    if method=="rob.mot.getJntData(1)":
                        calls+=1
                        if calls==4:
                            conn.recv(1024)
                            return
                        body=json.dumps(json.dumps([10*calls,0,0,0,0,0,0,0,0]))
                    conn.sendall(f"^{num}:".encode())
                    conn.sendall(body.encode()+b"$")
        server_thread = threading.Thread(target=send,daemon=True)
        server_thread.start()
        reader=Reader(cfg,(1,))
        reader.start()
        try:
            until(lambda:reader.snapshot() is not None)
            win.start_epc(EpcFeed(win.sim,reader,False))
            win.poll_feed()
            assert win.connections[0].text()=="EPC 只读"
            until(lambda: reader.snapshot().angles[1][0]==30)
            win.poll_feed()
            assert np.isclose(win.sim.target[6],np.pi/6)
            sleep(.7)
            win.poll_feed()
            assert win.feed is None and not win.running
            assert set(received)==set(mock.allowed)
        finally:
            reader.close()
            server_thread.join(2)
        assert not server_thread.is_alive() and not reader.thread.is_alive()
    print("PASS  loopback TCP, all 11 SDK reads, fragmented replies, timeout and disconnect")


def test_history():
    path = ROOT/"local/hrcsi.log"
    pairs = re.findall(r"msgid=(\d+) cmd=rob.mot.getJntData\(([0-3])\)\s*\n[^\n]+msgid=\1 response=([^\n]+)",path.read_text(errors="replace"))
    class LogClient:
        def syncSendMessage(self,command):
            assert command == f"rob.mot.getJntData({group})"
            return reply
    _,Mot,_ = modules("auto")
    mot = Mot(LogClient())
    count = Counter()
    for _,group,reply in pairs:
        assert len(vector(mot.getJntData(int(group))))==9
        count[group]+=1
    assert len(count)==4
    print("PASS  historical SDK responses",sum(count.values()),dict(count))


def test():
    app=QApplication([])
    win=create_window(app)
    win.cfg["joint_settings"] = None
    win.resize(1440,900)
    win.show()
    app.processEvents()
    try:
        win.timer.stop()
        cfg=win.cfg["epc"]
        assert win.load(win.cfg["scenes"][0])
        win.robot_demo()
        assert win.running and win.sim.demo and win.feed is None
        for bad in ("[1,NaN]",[True],["1"],"{}",[1]*10,[]):
            rejects(lambda:vector(bad))
        guard=ReadClient(cfg,(1,),True)
        for command in ("rob.mot.setEn(1, true)","rob.mot.getJntData(0)","rob.mot.getRatio(1)%"):
            rejects(lambda:guard.syncSendMessage(command),(PermissionError,))
        with patch("socket.socket",side_effect=AssertionError("offline mode opened a socket")):
            win.epc_dialog()
            app.processEvents()
            dlg = win.source.epc
            assert dlg.isVisible() and not app.activeModalWidget()
            dlg.sample.click()
            until(dlg.follow.isEnabled)
            assert "离线自测" in dlg.state.text() and "组 2" in dlg.details.toPlainText()
            rejects(lambda:dlg.reader.request("getSR","100",1))
            rejects(lambda:dlg.reader.request("nfsGetState",'bad%name',1))
            if "--preview" in sys.argv:
                win.canvas.refresh()
                assert win.grab().save(str(ROOT/"docs/EPC连接.png"))
            dlg.queries.click()
            for i,method in enumerate(QUERIES):
                dlg.query.setCurrentIndex(i)
                dlg.query_key.setText("demo" if method=="nfsGetState" else "0")
                dlg.query_button.click()
                until(dlg.query_button.isEnabled)
                assert "."+method+"(" in dlg.query_result.text(),dlg.query_result.text()
            dlg.follow.click()
            assert dlg.details.isEnabled() and not dlg.follow.isEnabled()
            assert not dlg.queries.isEnabled() and not dlg.stop.isEnabled()
            scroll = dlg.details.verticalScrollBar()
            assert scroll.maximum()>0
            scroll.setValue(1)
            sleep(.15)
            dlg.update_preview()
            assert scroll.value()==1
            win.sections["source"][0].click()
            assert not win.source.isVisible() and win.end_feed.isVisible()
            assert isinstance(win.feed,EpcFeed) and not win.sim.demo
            first = win.sim.target.copy()
            for _ in range(6):
                sleep(.1)
                win.poll_feed()
                win.sim.step(50)
            assert np.max(abs(win.sim.target-first))>.01
            assert win.connections[0].text()=="EPC 自测"
            r=win.feed.reader
            win.end_feed.click()
            assert dlg.mode.isEnabled() and dlg.queries.isEnabled() and dlg.sample.isEnabled()
            assert not win.feed and not r.thread.is_alive() and not win.running
            follow_test(win)
        print("PASS  --demo, offline preview, 8 optional SDK reads, follow and disconnect, no network")
        win.external(ROOT/"models/hr705/hr705_cad_photo.xml")
        r=Reader(cfg,(0,1,2,3),True)
        r.start()
        until(lambda:r.snapshot() is not None)
        snap=r.snapshot()
        r.close()
        assert len(r.joints(snap)[0])==20
        wrong=dict(snap.info)
        wrong[0]=dict(wrong[0],getGpRobotName="CO602M")
        rejects(lambda:r.joints(replace(snap,info=wrong)))
        rejects(lambda:r.joints(replace(snap,angles=dict(snap.angles)|{1:[0]*6})))
        r.latest=snap
        original=win.sim.data.qpos.copy()
        feed=EpcFeed(win.sim,r,True)
        feed.align()
        np.testing.assert_array_equal(win.sim.data.qpos,original)
        r.latest=replace(snap,timestamp=monotonic())
        (ids,goal),_=feed.receive()
        assert np.allclose(win.sim.data.ctrl[ids],goal)
        r.latest=replace(snap,timestamp=monotonic(),angles=snap.angles|{1:[500]*7})
        rejects(feed.receive,(ConnectionError,))
        rejects(lambda:EpcFeed(win.sim,r,False))
        np.testing.assert_array_equal(win.sim.data.qpos,original)
        r.latest=replace(snap,timestamp=monotonic())
        absolute=EpcFeed(win.sim,r,False)
        absolute.align()
        np.testing.assert_allclose(win.sim.data.ctrl,absolute.first)
        np.testing.assert_allclose(win.sim.data.qpos[4:],absolute.first)
        r.latest=replace(snap,timestamp=monotonic()-5)
        rejects(feed.receive,(TimeoutError,))
        win.reset()
        print("PASS  CAD, 20 axes, mismatched model, short vector, limits, stale frames")
        if "--history" in sys.argv:
            test_history()
        if "--tcp" in sys.argv:
            tcp_test(win)
    finally:
        win.close()


if __name__=="__main__":
    test()
