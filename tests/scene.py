"""Exercise actual viewport picking, edits, reloads and contact feedback offline."""
import os
os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from main import QApplication,create_window
from PySide6.QtCore import Qt,QPoint
from PySide6.QtTest import QTest
import mujoco as mj
import numpy as np
from isim import scene
from isim.engine import ROOT


def run(folder):
    app=QApplication([])
    w=create_window(app)
    w.cfg["joint_settings"]=None
    w.resize(1440,900)
    w.show()
    app.processEvents()
    w.timer.stop()
    b,c=w.builder,w.canvas
    def render():
        for _ in range(4):
            app.processEvents()
        c.refresh()
    def drag(p):
        QTest.mousePress(c,Qt.LeftButton,pos=p)
        QTest.mouseMove(c,p-QPoint(20,28))
        QTest.mouseRelease(c,Qt.LeftButton,pos=p-QPoint(20,28))
    def approach():
        w.sim.target[6]+=.18
        w.advance(1200)
    try:
        assert w.load(w.cfg['scenes'][0])
        w.robot_demo()
        w.sections['scene'][0].click()
        render()
        assert b.active() and not w.running and b.isVisible()
        initial=scene.defaults()
        center=c.project(w.sim.data.mocap_pos[0])[0].toPoint()
        assert c.pick_object(center)==(1,None)
        drag(center)
        moved=b.items
        assert moved!=initial and len(b.previous)==1
        assert tuple(f.value() for f in b.xyz)==b.current.xyz
        b.undo_btn.click()
        assert b.items==initial
        b.redo_btn.click()
        assert b.items==moved
        render()
        drag(next(a[2].toPoint() for a in c.axes() if a[0]==2))
        assert b.current.xyz[:2]==moved[0].xyz[:2] and b.current.xyz[2]>moved[0].xyz[2]
        b.rpy[1].setValue(35)
        w.reset()
        np.testing.assert_allclose(w.sim.data.mocap_pos[0]*1000,b.current.xyz)
        np.testing.assert_allclose(w.sim.data.mocap_quat[0],b.current.quat)
        approach()
        assert not w.sim.collision.pending
        print("PASS  pick, drag, Z handle, undo/redo, orientation and reset",flush=True)
        w.reset()
        b.default_btn.click()
        b.xyz[2].setValue(1200)
        assert b.items==initial and "重叠" in b.note.text(),(b.items,b.note.text())
        approach()
        h=w.sim.collision
        assert h.pending and h.magnitude>0 and "橙色障碍物" in w.alarms.toPlainText()
        assert not b.delete_btn.isEnabled()
        b.xyz[2].setValue(1600)
        assert h.pending and h.magnitude==0 and h.last_hit['resultant_N']>0
        w.ack_hit.click()
        assert not h.pending and b.delete_btn.isEnabled()
        w.reset()
        b.default_btn.click()
        b.enabled.click()
        approach()
        assert not w.sim.collision.pending
        w.reset()
        print("PASS  collision after restore, latch, clear force, confirmation and collision toggle",flush=True)
        b.clear_btn.click()
        assert not b.items and not w.sim.collision.obstacles
        b.add_btn.click()
        b.dims[0].setValue(155)
        b.title.setText("测试方块")
        b.rename()
        assert b.current.dims[0]==155 and b.current.name=="测试方块"
        b.copy_btn.click()
        assert len(b.items)==2
        b.delete_btn.click()
        assert len(b.items)==1
        for kind in ("bench","jig","board"):
            b.kind.setCurrentIndex(b.kind.findData(kind))
            b.add_btn.click()
            assert b.current.kind==kind,b.note.text()
        path=folder/"保存工位.json"
        xml=folder/"导出工位.xml"
        saved=b.items
        assert b.save_file(path) and scene.read_scene(path)==saved
        assert b.save_file(xml,True),b.note.text()
        assert mj.MjModel.from_xml_path(str(xml)).nmocap==4
        assert not b.save_file(scene.TEMPLATE,True)
        b.clear_btn.click()
        assert b.open_file(path) and b.items==saved
        path.write_text('{"format":"other"}')
        assert not b.open_file(path) and b.items==saved
        print("PASS  create, edit, copy, remove, save, reload, reject invalid JSON, compile MJCF",flush=True)
        assert w.load(w.cfg["scenes"][0])
        w.logs.clear()
        b.kind.setCurrentIndex(0)
        w.external(scene.ASSETS/"装配工作台.json")
        assert b.active() and b.isVisible() and b.current.uid==1 and len(b.items)==4
        render()
        if '--preview' in sys.argv:
            assert w.grab().save(str(ROOT/'docs/场景搭建.png'))
        w.reset()
        approach()
        assert w.sim.collision.pending and w.sim.collision.points[0]["obstacle"]=="epc_obstacle"
        w.reset()
        from dataclasses import replace
        # A new obstacle on the same trajectory must appear under its own id.
        assert b.commit((replace(initial[0],uid=23,name="测试挡板"),),23)
        approach()
        assert w.sim.collision.pending and w.sim.collision.points[0]["obstacle"]=="epc_obstacle_23"
        assert "测试挡板" in w.alarms.toPlainText()
        items=tuple(scene.preset(k,i) for i,k in enumerate(scene.PRESETS,1))
        assert mj.MjModel.from_xml_string(scene.xml(items)).nmocap==len(items)
        print("PASS  open workbench from demo, compile all presets")
    finally:
        w.close()


if __name__=="__main__":
    with TemporaryDirectory() as tmp:
        run(Path(tmp))
