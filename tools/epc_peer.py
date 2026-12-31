"""Standalone Python 3.8+ client for i-Sim. No vendor library or hardware calls."""
import argparse
import json
import socket
import sys
import threading
from queue import Queue,Empty
from time import monotonic

PROTOCOL = 'isim.epc/1'


class SimPeer:
    """Call read() continuously. Send controller setpoints only in response to current state."""
    def __init__(self,host,role,port=18706,local_ip=None):
        if role not in ('virtual','real'):
            raise ValueError('role must be virtual or real')
        source=(local_ip,0) if local_ip else None
        self.sock=socket.create_connection((host,port),timeout=3,source_address=source)
        self.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        self.stream=self.sock.makefile('rb')
        self.role=role
        self.state=None
        self.seq=0
        self.last_ping=0.
        self.send(dict(protocol=PROTOCOL,role=role))

    def send(self,packet):
        line=json.dumps(packet,allow_nan=False,separators=(',',':')).encode()
        if len(line)>65536:
            raise ValueError('packet too long')
        self.sock.sendall(line+b'\n')

    def read(self):
        while True:
            line=self.stream.readline(262144)
            if not line.endswith(b'\n'):
                raise ConnectionError('i-Sim closed or frame too large')
            msg=json.loads(line)
            if msg.get('type')=='rejected':
                raise ValueError(msg['reason'])
            if msg.get('type')=='accepted':
                continue
            if (msg.get('protocol')!=PROTOCOL or msg.get('source')!='sim' or
                msg.get('type')!='state' or (self.state and self.state['run_id']!=msg['run_id'])):
                raise ValueError('not current i-Sim session')
            self.state=msg
            if monotonic()-self.last_ping>.1:
                self.command('ping')
                self.last_ping=monotonic()
            return msg

    def command(self,op,**fields):
        if not self.state or (op!='ping' and self.state['owner']!=self.role):
            raise ValueError('no control authority')
        self.seq+=1
        self.send(dict(op=op,run_id=self.state['run_id'],frame=self.state['frame'],seq=self.seq,**fields))
        return self.seq

    def setpoint(self,names,q_rad):
        return self.command('set',names=names,q=q_rad,unit='rad')

    def trajectory(self,names,points):
        return self.command('path',names=names,points=points,unit='rad')

    def acknowledge(self,event):
        return self.command('ack',event=event)

    def close(self):
        self.stream.close()
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self,*args):
        self.close()


def relay(peer):
    """Line-oriented integration for an EPC program owning this subprocess."""
    queue=Queue(maxsize=8)
    def input_loop():
        for line in sys.stdin:
            queue.put(line)
        queue.put(None)
    threading.Thread(target=input_loop,daemon=True).start()
    while True:
        state=peer.read()
        print(json.dumps(state,separators=(',',':')),flush=True)
        try:
            line=queue.get_nowait()
        except Empty:
            continue
        if line is None:
            return
        msg=json.loads(line)
        if (not isinstance(msg,dict) or msg.get('op') not in ('set','path','stop','ack')
                or msg.get('run_id')!=state['run_id'] or state['owner']!=peer.role):
            raise ValueError('invalid session, role or operation')
        # Preserve the originating frame and sequence to reject delayed inputs.
        peer.send(msg)


def main():
    parser=argparse.ArgumentParser(description='EPC ↔ i-Sim, simulation feedback only')
    parser.add_argument('--host',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=18706)
    parser.add_argument('--bind')
    parser.add_argument('--role',choices=['real','virtual'],default='virtual')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--stdio',action='store_true',help='receive JSON commands via stdin, stream JSON states to stdout')
    mode.add_argument('--demo',action='store_true',help='send a simulation-only contact trajectory; confirm in i-Sim')
    parser.add_argument('--json',action='store_true',help='print each state as JSON')
    args=parser.parse_args()
    stage='init'
    last=0
    with SimPeer(args.host,args.role,args.port,args.bind) as peer:
        if args.stdio:
            return relay(peer)
        while True:
            state=peer.read()
            hit=state['collision']
            if args.json:
                print(json.dumps(state,ensure_ascii=False),flush=True)
            elif monotonic()-last>.4:
                print('sim %.3fs | J1_R %.5f rad | contact %.2f N | event %s pending %s'%(
                    state['sim_s'],state['position_rad'][state['names'].index('J1_R_Joint')],
                    hit['resultant_N'],hit['event'],hit['pending']),flush=True)
                last=monotonic()
            if not args.demo:
                continue
            names=['J1_R_Joint']
            if stage=='init':
                home=state['position_rad'][state['names'].index(names[0])]
                if hit['pending'] or abs(home-0.48)>.03:
                    raise ValueError('reset the i-Sim contact scene first')
                peer.trajectory(names,[dict(t=.4,q=[home+.06]),dict(t=1.2,q=[home+.19])])
                stage='approach'
            elif stage=='approach' and hit['pending']:
                stage='wait'
            elif stage=='wait' and not hit['pending']:
                peer.trajectory(names,[dict(t=1.,q=[home])])
                stage='return'


if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError,KeyboardInterrupt) as exc:
        raise SystemExit(str(exc))
