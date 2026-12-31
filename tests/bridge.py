"""Two independent local TCP roles with real MuJoCo physics. Never connects to a controller."""
import json
import os
import socket
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import numpy as np
import mujoco as mj
from main import create_window,QApplication
from PySide6.QtTest import QTest
from isim.engine import ROOT,Simulation,config
from isim.epc_bridge import Bridge
from tools.epc_peer import SimPeer


def run(owner,tmp):
    cfg=config()
    sim=Simulation(next(s for s in cfg['scenes'] if s['id']=='hr705_epc'))
    path=Path(tmp)/(owner+'.jsonl')
    b=Bridge(sim,dict(cfg['bridge'],port=0),owner,False,path)
    try:
        observer='virtual' if owner=='real' else 'real'
        with SimPeer('127.0.0.1',owner,b.port) as a,SimPeer('127.0.0.1',observer,b.port) as z:
            for _ in range(4):
                b.poll()
            assert len(b.roles)==2
            def step(n=0):
                b.poll()
                if n and b.moving:
                    sim.step(n)
                b.publish()
                left,right=a.read(),z.read()
                assert left==right
                assert left['source']=='sim' and len(left['position_rad'])==20
                return left
            origin=step()
            j=origin['names'].index('J1_R_Joint')
            home=origin['position_rad'][j]
            names=['J1_R_Joint']
            def rejected(peer,**kwargs):
                packet=dict(run_id=b.run_id,frame=b.frame,op='set',unit='rad',names=names,q=[home-.1],seq=1)
                peer.send(dict(packet,**kwargs))
                b.poll()
                b.publish()
                try:
                    peer.read()
                    raise AssertionError('accepted invalid command')
                except ValueError:
                    pass
                assert a.read()==z.read()
            rejected(z)
            rejected(a,run_id='stale')
            rejected(a,unit='deg')
            rejected(a,q=[6.4])
            rejected(a,op='path',points=[dict(t=.2,q=[home]),dict(t=.1,q=[home])])
            assert not b.moving and sim.motion.track is None
            a.trajectory(names,[dict(t=.4,q=[home+.06]),dict(t=1.2,q=[home+.19])])
            state=step(100)
            assert state['command']['op']=='path' and state['position_rad'][j]>home
            rejected(a,seq=a.seq)
            state=step(1400)
            hit=state['collision']
            assert hit['pending'] and hit['resultant_N']>0 and hit['force_N'][2]<0
            assert hit['contacts'][0]['link']=='J7_R_Link'
            assert sim.motion.track is None
            # Independent check: sum of J^T times world forces equals solver constraint effort.
            tau=np.zeros(sim.model.nv)
            for point in hit['contacts']:
                mj.mj_applyFT(sim.model,sim.data,np.array(point['force_N']),np.zeros(3),
                              np.array(point['xyz_m']),sim.model.body(point['link']).id,tau)
            assert np.allclose(tau,sim.data.qfrc_constraint,atol=1e-5),(tau,sim.data.qfrc_constraint)
            assert step(100)['sim_s']==state['sim_s']
            rejected(a,seq=90)
            rejected(a,seq=89,frame=1,op='ack',event=1)
            rejected(a,seq=91,op='ack',event=0)
            a.acknowledge(hit['event'])
            idle=step(100)
            assert not idle['collision']['pending'] and idle['sim_s']==state['sim_s']
            a.trajectory(names,[dict(t=1.,q=[home])])
            back=step(1800)
            assert abs(back['position_rad'][j]-home)<.001 and not back['collision']['contacts']
            assert back['collision']['event']==1 and back['collision']['last_hit']['resultant_N']>0
            a.setpoint(names,[home+.18])
            again=step(500)
            assert again['collision']['pending'] and again['collision']['event']==2
            b.ack(2)
            step()
            a.setpoint(names,[home])
            step(300)
            assert b.moving
            next(p for p in b.peers if p.role==owner).last-=5
            b.poll()
            assert not b.moving and b.roles==[observer]
            with SimPeer('127.0.0.1',owner,b.port) as new:
                b.poll()
                b.publish()
                assert new.read()==z.read()
                new.setpoint(b.names,sim.rest.tolist())
                b.poll()
                assert b.moving and np.allclose(sim.target,sim.rest)
                new.command('stop')
                b.poll()
                assert not b.moving
            b.poll()
            assert b.roles==[observer]
            print('PASS',owner,'dual feedback, authority, trajectory, alarm %.3f s %.3f N, force direction, ack/return, repeat, timeout'%(state['sim_s'],hit['resultant_N']),flush=True)
    finally:
        b.close()
    records=[json.loads(t) for t in path.read_text().splitlines()]
    assert len({r['run_id'] for r in records if r['type']=='state'})==1
    assert records[0]['type']=='workcell' and records[0]['objects'][0]['obstacle']=='epc_obstacle'
    assert any(r['type']=='command' for r in records)


def stdio_test():
    import subprocess,sys
    cfg=config()
    sim=Simulation(next(s for s in cfg['scenes'] if s['id']=='hr705_epc'))
    b=Bridge(sim,dict(cfg['bridge'],port=0),'real')
    child=subprocess.Popen([sys.executable,str(ROOT/'tools/epc_peer.py'),'--role','real','--port',str(b.port),'--stdio'],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    try:
        end=monotonic()+3
        while not b.roles and monotonic()<end:
            b.poll()
            QTest.qWait(5)
        assert b.roles==['real']
        b.publish()
        msg=json.loads(child.stdout.readline())
        packet=dict(run_id=msg['run_id'],frame=msg['frame'],seq=10,op='set',names=['H1_Joint'],q=[.1],unit='rad')
        child.stdin.write(json.dumps(packet)+'\n')
        child.stdin.flush()
        for _ in range(20):
            QTest.qWait(10)
            b.poll()
            if b.moving:
                sim.step(50)
            b.publish()
            if json.loads(child.stdout.readline())['position_rad'][4]>0:
                break
        assert b.moving and sim.data.qpos[8]>0
        print('PASS  stdio EPC subprocess -> joint command -> simulated head position',flush=True)
    finally:
        b.close()
        child.terminate()
        child.wait(timeout=2)


def gui(tmp):
    app=QApplication([])
    w=create_window(app)
    w.cfg['joint_settings']=None
    w.cfg['output']=tmp
    w.resize(1440,900)
    w.show()
    app.processEvents()
    try:
        assert w.load(w.cfg['scenes'][0])
        w.robot_demo()
        w.source_dialog()
        w.source.select(3)
        ui=w.source.bridge
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0))
            ui.port.setText(str(sock.getsockname()[1]))
        ui.save.setChecked(True)
        ui.demo.click()
        assert isinstance(w.feed,Bridge),ui.details.text()
        def wait(test):
            end=monotonic()+10
            while not test() and monotonic()<end:
                QTest.qWait(20)
            assert test(),w.logs.toPlainText()[-400:]
        wait(lambda:w.ack_hit.isVisible())
        assert '仿真碰撞' in w.alarms.toPlainText()
        if '--preview' in __import__('sys').argv:
            app.processEvents()
            assert w.grab().save(str(ROOT/'docs/EPC碰撞联调.png'))
        w.show_section('scene')
        bridge=w.feed
        assert not w.builder.delete_btn.isEnabled()
        w.builder.xyz[2].setValue(1550)
        assert w.feed is bridge and w.sim.collision.pending
        assert not w.sim.collision.points and w.sim.collision.last_hit['resultant_N']>0
        QTest.qWait(150)
        w.ack_hit.click()
        wait(lambda:w.sim.data.time>2.)
        assert not w.ack_hit.isVisible() and not w.sim.collision.points
        assert abs(w.sim.data.qpos[10]-w.sim.rest[6])<.002
        w.reset()
        assert not w.feed and not w.sim.collision.pending and not w.running
        assert w.builder.add_btn.isEnabled()
        assert any('"type":"fixture"' in path.read_text() for path in Path(tmp).rglob('*.jsonl'))
        w.show_section("source")
        ui.save.setChecked(False)
        ui.demo.click()
        assert isinstance(w.feed,Bridge),ui.details.text()
        assert w.sim.data.mocap_pos[0,2]==1.55
        wait(lambda:w.sim.data.time>1.35 or w.sim.collision.pending)
        assert not w.sim.collision.pending and not w.sim.collision.points
        w.reset()
        print('PASS  GUI local peer, live edits, confirmation, retreat, restart with edited workcell')
    finally:
        w.close()


if __name__=='__main__':
    with TemporaryDirectory() as tmp:
        run('real',tmp)
        run('virtual',tmp)
        stdio_test()
        gui(tmp)
