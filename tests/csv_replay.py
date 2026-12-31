"""Check File/Open is passive and only Run takes control of the local robot."""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
import numpy as np
from main import QApplication,create_window
from isim.engine import ROOT


def run(tmp):
    app=QApplication([])
    w=create_window(app)
    w.cfg["joint_settings"]=None
    w.cfg["output"]=str(tmp)
    w.resize(1440,900)
    w.show()
    app.processEvents()
    w.timer.stop()
    ui=w.source

    def choose(path):
        with patch("isim.pose_ui.QFileDialog.getOpenFileName",return_value=(str(path),"")):
            ui.open_csv_btn.click()
        app.processEvents()

    try:
        demo=w.cfg["scenes"][0]
        assert w.load(demo)
        w.source_dialog()
        ui.select(2)
        s=w.sim
        assert not ui.run_csv_btn.isEnabled()
        initial=s.data.qpos.copy()
        sample=ROOT/"config/示例关节轨迹.csv"
        choose(sample)
        assert not w.running and s.motion.track is None and np.array_equal(initial,s.data.qpos)
        assert ui.run_csv_btn.isEnabled() and "5 帧" in ui.csv_summary.text()
        if "--preview" in sys.argv:
            w.canvas.refresh()
            assert w.grab().save(str(ROOT/"docs/CSV轨迹回放.png"))
        choose("")
        assert ui.trajectory is not None
        ui.even.setChecked(True)
        ui.dt.setValue(.25)
        ui.relative.setCurrentIndex(1)
        ids=ui.trajectory.ids
        s.data.ctrl[ids[0]]+=.05
        start=s.data.ctrl[ids].copy()
        with patch("isim.pose_ui.QFileDialog.getOpenFileName",side_effect=AssertionError("unexpected dialog")):
            ui.run_csv_btn.click()
        assert w.running and np.allclose(s.motion.track[2],[0,1,1.25,1.5,1.75,2])
        assert np.allclose(s.motion.track[3][1],start)
        s.step(1100)
        assert not np.allclose(s.data.qpos,initial)
        w.reset()
        assert ui.run_csv_btn.isEnabled()
        ui.relative.setCurrentIndex(0)
        ui.even.setChecked(False)
        bad=tmp/"bad.csv"
        bad.write_text("time_s,joint,q_rad\n0,J1_R_Joint,0\n1,J1_R_Joint,999\n")
        choose(bad)
        ui.run_csv_btn.click()
        assert not w.running and s.motion.track is None and "超出" in ui.msg.text()
        bad.write_text("broken\n")
        choose(bad)
        assert not ui.run_csv_btn.isEnabled() and ui.trajectory is None
        w.robot_demo()
        choose(sample)
        assert s.demo and w.running and s.motion.track is None
        print("PASS  open/cancel, no motion, independent run, pose and interval at run, invalid file, demo unaffected")

        spec=next(a for a in w.cfg["scenes"] if a["id"]=="hr705_epc")
        assert w.load(spec)
        assert not ui.run_csv_btn.isEnabled()
        w.source_dialog()
        ui.select(2)
        w.record.click()
        path=w.rec.path
        w.sim.target[6]+=.05
        w.advance(50)
        w.rec.append(w.sim.data)
        w.record.click()
        choose(path)
        assert ui.trajectory.values.shape==(2,20)
        np.testing.assert_allclose(ui.trajectory.values[-1],w.sim.data.ctrl)
        ui.run_csv_btn.click()
        assert w.running and w.sim.motion.track is not None
        w.reset()
        for name in sys.argv[1:]:
            if name.startswith("--"):
                continue
            choose(name)
            assert ui.run_csv_btn.isEnabled() and not w.running,ui.msg.text()
            ui.run_csv_btn.click()
            assert w.running and w.sim.motion.track is not None,ui.msg.text()
            w.sim.step(int((ui.trajectory.times[-1]+1.1)/w.sim.model.opt.timestep))
            print("PASS ",ui.csv_summary.text().replace("\n"," "),w.sim.data.time)
            w.reset()
        assert w.load(demo)
        choose(path)
        assert not ui.run_csv_btn.isEnabled() and "当前模型" in ui.msg.text()
        print("PASS  recorder roundtrip, repeated identical time, reload clears selection, model mismatch")
    finally:
        w.close()


if __name__=="__main__":
    with TemporaryDirectory() as folder:
        run(Path(folder))
