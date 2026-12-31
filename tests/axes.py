"""Check HR705 positive joint rotation in the parent frame, including wrist roll."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import csv
import json
import mujoco as mj
import numpy as np

from isim.engine import config, Simulation, Recorder
from isim.joint_settings import JointSettings
from isim.motion import read_trajectory
from isim.epc import EpcFeed, GROUPS
from isim.hr705_axes import CONVENTION


def test():
    scenes=[spec for spec in config()["scenes"] if spec["id"].startswith("hr705") or spec.get("station")]
    assert len(scenes)==6
    axes=np.array([[0,-1,0],[1,0,0],[0,-1,0],[1,0,0],[0,-1,0],[1,0,0],[0,-1,0]])
    for spec in scenes:
        s=Simulation(spec)
        m,d=s.model,s.data
        arm=s.motion.arms["R"]
        left=s.motion.arms["L"]
        home=[.48,.85,-1.57,-1.15,0,0,0] if s.cad else [.48,1.23,-1.57,-1.29,0,0,0]
        np.testing.assert_allclose(d.qpos[arm.q],home)
        np.testing.assert_allclose(d.ctrl[arm.act],home)
        np.testing.assert_allclose(m.actuator_ctrlrange[arm.act[1]],[-1.92,1.31] if s.cad else [-1.31,1.92])
        np.testing.assert_allclose(m.jnt_range[m.actuator_trnid[arm.act,0]],m.actuator_ctrlrange[arm.act])
        left_pose=d.xmat[left.body].copy()
        for i,axis in enumerate(axes):
            s.reset()
            body=m.body(f"J{i+1}_R_Link").id
            base=d.xmat[body].reshape(3,3).copy()
            for step in [-.02,.02]:
                s.reset()
                q=np.array(home)
                q[i]+=step
                # Independent simulated EPC frame. A second inversion in the input layer must fail.
                snap=SimpleNamespace(timestamp=1.,info={1:dict(getGpRobotName="RIGHT")})
                r=SimpleNamespace(sample=True,cfg={},groups=(1,),snapshot=lambda:snap,
                                  joints=lambda _: (GROUPS[1],q))
                feed=EpcFeed(s,r,False)
                feed.align()
                np.testing.assert_allclose(d.qpos[arm.q],q)
                np.testing.assert_allclose(d.xmat[left.body],left_pose,atol=1e-12)
                R=base.T@d.xmat[body].reshape(3,3)
                omega=(R-R.T)/(2*np.sin(step))
                np.testing.assert_allclose(omega[[2,0,1],[1,2,0]],axis,atol=1e-10)
        print("PASS  signed 7-axis rotations, EPC alignment, left arm and reset",spec['id'])
    with TemporaryDirectory() as folder:
        s.reset()
        r=Recorder(dict(output=folder),s)
        s.step(2)
        r.append(s.data)
        r.close()
        records=list(csv.reader(r.path.read_text(encoding="utf-8-sig").splitlines()))
        assert records[1][-1]==CONVENTION
        np.testing.assert_allclose(read_trajectory(r.path,s)[2][0],s.rest)
        sign=np.array([-1,-1,-1,1,-1,1,-1])
        path=Path(folder)/'old.csv'
        with path.open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(records[0][:-1])
            for row in records[1:]:
                for k in range(7):
                    row[records[0].index(f'ctrl_{6+k}')]=str(sign[k]*(k+1)/10)
                writer.writerow(row[:-1])
        np.testing.assert_allclose(read_trajectory(path,s)[2][0,6:13],np.arange(1,8)/10)
        settings=Path(folder)/'limits.json'
        original={s.spec['id']:{"J2_R_Joint":[-60,72],"J4_R_Joint":[-60,72]}}
        settings.write_text(json.dumps(original))
        limits=JointSettings(s,settings)
        assert not limits.error and json.loads(settings.read_text())==original
        np.testing.assert_allclose(np.degrees(s.model.actuator_ctrlrange[[7,9]]),[[-72,60],[-60,72]])
        limits.save({})
        assert JointSettings(s,settings).load()[s.spec['id']]["J2_R_Joint"]==[-72,60]
        print("PASS  legacy CSV, current CSV and limit conversion exactly once")


if __name__=="__main__":
    test()
