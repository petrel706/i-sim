"""Explicit start of the two-way simulation interface in the right sidebar."""
import sys

from PySide6.QtCore import QProcess
from PySide6.QtWidgets import QCheckBox,QComboBox,QFormLayout,QLineEdit,QPushButton,QVBoxLayout,QWidget
from .engine import ROOT,output_file
from .epc_bridge import Bridge
from .widgets import label


class BridgePanel(QWidget):
    def __init__(self,win):
        super().__init__()
        self.win=win
        cfg=win.cfg['bridge']
        box=QVBoxLayout(self)
        box.setContentsMargins(0,0,0,0)
        self.options=QWidget()
        form=QFormLayout(self.options)
        form.setContentsMargins(0,0,0,0)
        self.mode=QComboBox()
        self.mode.addItems(['仅本机测试','有线 EPC + 本机虚拟端'])
        self.owner=QComboBox()
        self.owner.addItems(['虚拟端主控','真实端主控'])
        self.bind=QLineEdit(cfg['bind'])
        self.peer=QLineEdit(cfg['peer'])
        self.port=QLineEdit(str(cfg['port']))
        self.save=QCheckBox('保存指令与反馈 JSONL')
        for text,field in [('连接方式',self.mode),('控制权限',self.owner),('本机 IP',self.bind),('EPC 地址',self.peer),('TCP 端口',self.port)]:
            form.addRow(text,field)
        form.addRow(self.save)
        box.addWidget(self.options)
        self.mode.currentIndexChanged.connect(self.network)
        self.listen=QPushButton('打开碰撞场景并监听')
        self.listen.clicked.connect(lambda:self.start(False))
        box.addWidget(self.listen)
        self.demo=QPushButton('本机自测 · 碰撞与退回')
        self.demo.setObjectName('primary')
        self.demo.clicked.connect(lambda:self.start(True))
        box.addWidget(self.demo)
        self.network(0)
        self.details=label('启动时保留工位并复位机器人。自测未碰撞时，可到「场景搭建」恢复默认布局。仅控制仿真。','sub')
        self.details.setWordWrap(True)
        box.addWidget(self.details)
        self.process=QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.client_output)

    def network(self,index):
        for field in (self.bind,self.peer):
            field.setEnabled(bool(index))
        self.demo.setVisible(not index)

    def client_output(self):
        msg=bytes(self.process.readAllStandardOutput()).decode(errors='replace').strip()
        if msg and not msg.startswith('sim '):
            self.win.log('虚拟端 · '+msg[:180],True)

    def connected(self,on):
        self.options.setVisible(not on)
        self.listen.setVisible(not on)
        self.demo.setVisible(not on and self.mode.currentIndex()==0)
        if not on:
            if self.process.state()!=QProcess.NotRunning:
                self.process.kill()
                self.process.waitForFinished(500)
            self.details.setText('已停止监听。重新启动时保留当前工位。')

    def start(self,demo):
        w=self.win
        cfg=w.cfg['bridge'].copy()
        try:
            cfg.update(port=int(self.port.text()),bind=self.bind.text().strip(),peer=self.peer.text().strip())
            if not 1<=cfg['port']<=65535:
                raise ValueError('TCP 端口须在 1–65535 之间')
            if demo:
                self.owner.setCurrentIndex(0)
            spec=next(s for s in w.cfg['scenes'] if s['id']=='hr705_epc')
            if not w.load(spec):
                return
            w.show_section('source')
            record=output_file(w.cfg,'jsonl') if self.save.isChecked() else None
            bridge=Bridge(w.sim,cfg,('virtual','real')[self.owner.currentIndex()],bool(self.mode.currentIndex()),record)
        except (ValueError,OSError,OverflowError) as exc:
            self.details.setText('启动失败 · '+str(exc))
            w.log(self.details.text(),True)
            return
        w.feed=bridge
        w.source.connected(True)
        w.start()
        w.log('仿真双向监听 · '+', '.join(str(s.getsockname()) for s,_,_ in bridge.listeners))
        if record:
            w.log('指令与反馈记录 · '+str(record))
        if demo:
            self.process.start(sys.executable,[str(ROOT/'tools/epc_peer.py'),'--port',str(bridge.port),'--demo'])

    def update_state(self,bridge):
        c=bridge.sim.collision
        roles={'virtual':'虚拟端','real':'真实端'}
        status='、'.join(roles[r] for r in bridge.roles) or '等待连接'
        self.win.connections[0].setText(status)
        sim=bridge.sim
        msg='碰撞待确认' if c.pending else '执行中' if bridge.moving else '等待新指令'
        self.win.state.setText(msg)
        rows=[f'{status} · {msg}',f'主控  {roles[bridge.owner]}    TCP {bridge.port}',
              '','障碍物对机器人 · 世界坐标系',
              f'合力 {c.magnitude:.2f} N    峰值 {c.peak:.2f} N',
              'XYZ / N   '+'   '.join(f'{v:.2f}' for v in c.force)]
        if c.points:
            rows.append(f"接触 {c.points[0]['link']}   共 {len(c.points)} 点")
        rows+=['','腕部位置 XYZ / mm']
        for side,arm in sim.motion.arms.items():
            rows.append(('右' if side=='R' else '左')+'    '+'   '.join(f'{v:.1f}' for v in arm.pose()[0]*1000))
        if c.pending:
            rows+=['','已冻结仿真。确认后等待新指令。']
        self.details.setText('\n'.join(rows))
