"""Real Qt controls, MuJoCo and MP4 I/O, local models only."""
import csv
import os
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from main import create_window
from PySide6.QtWidgets import QApplication, QMessageBox, QFileDialog
from PySide6.QtTest import QTest
from PySide6.QtCore import Qt
import av
import numpy as np

from isim.engine import ROOT
from isim.media import Playback
from isim.compare import reference, metrics


def test():
    app = QApplication([])
    errors = []
    QMessageBox.warning = lambda _, title, msg: errors.append((title,msg))
    win = create_window(app)
    win.cfg["joint_settings"] = None
    win.resize(1440,900)
    win.show()
    app.processEvents()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            win.cfg["output"] = tmp
            scenes = win.cfg["scenes"]
            assert win.load(scenes[0]), errors
            app.processEvents()
            win.canvas.refresh()
            if "--preview" in sys.argv:
                assert win.grab().save(str(ROOT/"docs/界面预览.png"))
            assert [a.text() for a in win.menus.actions()]==["文件","编辑","仿真","场景","机器人","传感器","数据分析","设置","帮助"]
            assert win.signal.count()==24 and len(win.rows)==7
            assert win.group.currentText()=="右臂" and win.pages.currentIndex()==0
            d = win.sim.data
            assert np.allclose(d.body("J7_L_Link").xpos * [1,-1,1], d.body("J7_R_Link").xpos)
            assert win.canvas.image.width()>320
            win.search.setText("差速")
            assert win.items["hr705"].isHidden() and not win.items["car"].isHidden()
            win.search.clear()
            win.step.click()
            assert abs(d.time-.002)<1e-8
            win.reset()
            assert d.time==0
            win.record.click()
            win.video_btn.click()
            assert win.video is not None, errors
            movie = win.video.path
            win.mode.setCurrentIndex(1)
            before = d.qpos.copy()
            j,_,slider = win.rows[0]
            slider.setValue(1100)
            assert d.ctrl[j]>0 and np.allclose(before,d.qpos)
            win.advance(64)
            assert not np.allclose(before,d.qpos)
            win.mode.setCurrentIndex(0)
            win.group.setCurrentIndex(5)
            assert len(win.rows)==24
            win.group.setCurrentIndex(0)
            for index in range(5):
                win.tabs.button(index).click()
                assert win.pages.currentIndex()==index
            win.toggle_contacts()
            win.toggle_contacts()
            win.demo.click()
            assert win.running and win.sim.demo
            win.timer.stop()
            for _ in range(5):
                win.advance(17)
            win.pause_btn.click()
            assert not win.running and len(win.trace.points)>5
            win.change_tab(2)
            assert "N·m" in win.live.text()
            assert win.torque.points[-1][1]==d.qfrc_actuator[win.sim.model.jnt_dofadr[win.signal.currentData()]]
            win.capture()
            assert len(list(Path(tmp).glob("*.png")))==1
            path = win.rec.path
            t = d.time
            win.stop_btn.click()
            assert win.rec is None and win.video is None and d.time==t and not win.demo.isChecked()
            with path.open(encoding="utf-8-sig") as f:
                rows = list(csv.reader(f))
                assert len(rows)==8 and rows[1][0]=="sim"
                assert len(rows[0])==len(rows[2])==73 and rows[0][-1]=="axis_convention"
            with av.open(str(movie)) as file:
                frames = list(file.decode(video=0))
                assert len(frames)==7 and abs(frames[-1].time-t)<.001
            dialog = Playback(win,movie)
            dialog.show()
            QTest.qWait(60)
            dialog.pause()
            dialog.slider.setValue(100)
            dialog.seek()
            assert not dialog.screen.pixmap().isNull()
            dialog.close()
            ref = Path(tmp)/"input.csv"
            ref.write_text("time_s,joint,q_rad\n0,J1_R_Joint,0\n1,J1_R_Joint,0\n")
            assert "1.000°" in metrics([(0,1),(1,1)],reference(ref,"J1_R_Joint"))
            with patch.object(QFileDialog,"getOpenFileName",return_value=(str(ref),"")):
                win.import_data()
                assert "RMSE" in win.comparison.text()
            win.reset()
            assert d.time==0 and not win.demo.isChecked()
            win.timer.start()
            win.play.click()
            QTest.qWait(350)
            win.pause_btn.click()
            assert win.sim.data.time>0 and not win.running
            print("PASS   9 menus, 5 tabs, controls, torque, comparison, MP4, CSV, PNG, timer",flush=True)
            for spec in scenes[1:]:
                item = win.items[spec["id"]]
                item.parent().setExpanded(True)
                win.tree.scrollToItem(item)
                app.processEvents()
                rect = win.tree.visualItemRect(item)
                QTest.mouseClick(win.tree.viewport(),Qt.LeftButton,pos=rect.center())
                app.processEvents()
                assert win.sim.spec==spec, (spec,errors)
                start = win.sim.data.mocap_pos.copy()
                win.step.click()
                assert win.sim.data.time>0
                if spec.get("station"):
                    win.advance(120)
                    assert not np.allclose(win.sim.data.mocap_pos,start)
                    win.reset()
                    assert np.allclose(win.sim.data.mocap_pos,start)
                print("PASS  ",spec["name"],flush=True)
            last = win.sim
            win.external(Path(tmp)/"missing.xml")
            assert win.sim is last and len(errors)==1 and "失败" in win.alarms.toPlainText(), errors
            win.external(ROOT/"models/samples/car.xml")
            assert win.sim.spec["id"]=="local"
            assert win.load(scenes[0]), errors
            win.resize(1190,674)
            app.processEvents()
            win.tick()
            assert win.canvas.image.width()==win.canvas.width()
            assert len(errors)==1,errors
            print("PASS   Failed model retention, alarm, external model and resize")
    finally:
        win.close()


if __name__ == "__main__":
    test()
