"""Check CAD default and home poses, control limits and dynamic motion."""
import math
import numpy as np
import mujoco as mj
from isim.engine import Simulation, config
from isim.motion import named_frame


def test():
    s = Simulation(next(sc for sc in config()["scenes"] if sc["id"]=="hr705_cad"))
    m, d = s.model, s.data
    assert (m.nv,m.nu,m.nexclude)==(24,20,6)
    assert np.all(m.dof_damping>0) and np.count_nonzero(m.body_gravcomp)==20 and m.jnt_actgravcomp[4:].all()
    assert np.allclose(m.opt.gravity,[0,0,-9.81]) and m.opt.timestep==.001
    assert np.array_equal(m.actuator_trnid[:,0],np.arange(4,24))
    assert m.actuator_forcelimited.all() and m.actuator_ctrllimited.all()
    assert np.allclose(m.actuator_forcerange,m.jnt_actfrcrange[4:])
    assert np.allclose(m.actuator_ctrlrange,m.jnt_range[4:])
    assert np.all(s.max_step>0)
    assert named_frame(m,["J7_R__Joint"],[0])[0][0]==m.actuator("J7_R_Joint").id
    # Disabling all drives must release the pose under gravity.
    assert np.allclose(d.qfrc_actuator,d.qfrc_bias)
    m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_ACTUATION
    mj.mj_forward(m,d)
    assert np.max(abs(d.qacc))>1 and not d.qfrc_actuator.any()
    m.opt.disableflags &= ~int(mj.mjtDisableBit.mjDSBL_ACTUATION)
    print("PASS  turning off actuator forces exposes gravity")
    for key in ("zero","home"):
        if key=="zero":
            mj.mj_resetData(m,d)
            mj.mj_forward(m,d)
        else:
            s.reset()
        assert d.ncon==0
        mj.mj_step(m,d,nstep=60000)
        assert not d.warning.number.any() and math.isclose(d.time,60.)
        assert np.max(abs(d.qvel))<.001
        error=np.max(abs(np.degrees(d.ctrl-d.qpos[4:])))
        assert error<.01 and np.max(abs(d.qfrc_actuator))>10
        print(f"PASS  {key} 60 s, maximum steady joint error {error:.4f} deg")
    s.reset()
    s.set_demo(True)
    max_ratio = 0.
    peak = np.zeros(m.nu)
    for _ in range(3000):
        s.step(20)
        max_ratio=max(max_ratio,np.max(abs(d.qvel[4:])/m.actuator_user[:,0]))
        peak=np.maximum(peak,abs(d.qfrc_actuator[4:]))
    assert math.isclose(d.time,60.) and np.all(peak<=m.actuator_forcerange[:,1]+1e-6)
    assert max_ratio<1 and np.all(peak[[6,7,13,14]]>1)
    print(f"PASS  demo 60 s, max sampled speed / reference {max_ratio:.3f}")
    for arm in s.motion.arms.values():
        s.reset()
        start=arm.pose()[0]
        target=start+[0,0,.04]
        s.motion.move(arm.act,arm.solve(target),1.5)
        s.step(3000)
        error=np.linalg.norm(arm.pose()[0]-target)
        assert error<.001
        print(f"PASS  {m.body(arm.body).name} lift 40 mm, final position error {error*1000:.2f} mm")
    s.reset()
    s.target[:]=s.rest+.12
    s.step()
    assert np.allclose(d.ctrl-s.rest,s.max_step)
    s.step(2500)
    assert np.allclose(d.ctrl,s.target)
    print("PASS  all 20 actuator reference rates and signed torque bounds")


if __name__=="__main__":
    test()
