"""Offscreen regression for the HR705 sidebar and persisted per-scene limits."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from main import QApplication, create_window
from isim.motion import checked


def test():
    app = QApplication([])
    w = create_window(app)
    w.resize(1440,900)
    w.show()
    app.processEvents()
    w.timer.stop()
    with TemporaryDirectory() as tmp:
        prefs = Path(tmp)/"limits.json"
        w.cfg["joint_settings"] = str(prefs)
        try:
            demo,cad = w.cfg["scenes"][:2]
            assert w.load(demo)
            app.processEvents()
            p,s = w.pose,w.sim
            assert p.isVisible() and "MuJoCo" not in w.stat.text()
            w.robot_demo()
            for key in ("pose","status","source","pose"):
                w.sections[key][0].click()
                assert w.running and s.demo and not app.activeModalWidget()
                assert sum(content.isVisible() for bar,content in w.sections.values())<=1
            assert p.isVisible()
            w.reset()
            for side,count in enumerate((7,7,4,2)):
                p.side.setCurrentIndex(side)
                app.processEvents()
                assert len(p.ids)==count==sum(b.isVisible() for b in p.boxes)
                assert p.mode.model().item(1).isEnabled()==(side<2)
                target = s.target.copy()
                p.sliders[0].setValue(-12000)
                assert p.boxes[0].value()==-12 and w.running
                target[p.ids[0]] = np.radians(-12)
                assert np.allclose(s.target,target)
                w.reset()
            p.side.setCurrentIndex(0)
            p.live.setChecked(False)
            joint = p.ids[0]
            field = p.boxes[0]
            field.setFocus()
            field.selectAll()
            QTest.keyClicks(field,"-12.5")
            QTest.keyClick(field,Qt.Key_Return)
            assert p.sliders[0].value()==-12500 and not w.running
            p.sliders[1].setValue(-54000)
            assert p.boxes[1].value()==-54 and np.allclose(s.target,s.rest)
            p.move_btn.click()
            s.step(1200)
            assert np.allclose(np.degrees(s.target[p.ids[:2]]),[-12.5,-54])
            w.reset()
            p.mode.setCurrentIndex(1)
            p.sliders[2].setValue(p.sliders[2].value()+20000)
            assert p.sliders[2].value()==round(1000*p.boxes[2].value())
            p.move_btn.click()
            assert w.running and s.motion.track is not None
            print("PASS  folding, 20 axes, synchronized keyboard and sliders, staged motion and IK")
            w.reset()
            home = s.rest.copy()
            defaults = s.model.actuator_ctrlrange.copy()
            p.mode.setCurrentIndex(2)
            p.lows[0].setValue(20)
            p.highs[0].setValue(10)
            p.move_btn.click()
            assert not prefs.exists() and "小于" in p.message.text()
            p.lows[0].setValue(-15)
            w.robot_demo()
            p.move_btn.click()
            assert prefs.is_file() and not w.running and not s.demo
            limits = defaults.copy()
            limits[joint] = np.radians([-15,10])
            assert np.array_equal(s.model.actuator_ctrlrange,limits)
            assert np.array_equal(s.motion.arms["R"].limits,limits[p.ids])
            assert s.rest[joint]==limits[joint,1]
            try:
                checked(s.model,[joint],np.radians([11]))
                raise AssertionError("excess feedback accepted")
            except ValueError:
                pass
            w.robot_demo()
            for _ in range(20):
                s.step(100)
                assert limits[joint,0]<=s.target[joint]<=limits[joint,1]
            w.reset()
            assert w.load(cad)
            assert np.array_equal(w.sim.model.actuator_ctrlrange,p.settings.defaults)
            assert w.load(demo)
            assert np.array_equal(w.sim.model.actuator_ctrlrange,limits)
            assert p.boxes[0].minimum()==-15 and p.sliders[0].maximum()==10000
            p.side.setCurrentIndex(1)
            assert p.boxes[0].minimum()<-15
            p.side.setCurrentIndex(0)
            p.mode.setCurrentIndex(2)
            p.read_btn.click()
            assert np.array_equal(w.sim.model.actuator_ctrlrange,defaults)
            assert np.array_equal(w.sim.rest,home)
            print("PASS  invalid limits, target bounds, unchanged axes, feedback, persistence and restore")
            w.resize(1120,620)
            for section in ("pose","source"):
                w.show_section(section)
                for mode in range(3 if section=="pose" else 4):
                    (p.mode if section=="pose" else w.source.channel).setCurrentIndex(mode)
                    for _ in range(4):
                        app.processEvents()
                    scroll = w.sections[section][1].scroll
                    assert scroll.widget().width()<=scroll.viewport().width(),(section,mode,scroll.widget().size(),scroll.viewport().size())
            print("PASS  compact viewport, all editor modes and data sources")
        finally:
            w.close()


if __name__=="__main__":
    test()
