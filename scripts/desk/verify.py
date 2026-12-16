"""Run only against a new, isolated Fortress server in a test domain."""
import binascii, os, pty, json, select, struct, subprocess, sys, time, tty
from time import monotonic as now

assert os.environ['ROS_DOMAIN_ID']=='97'
master,slave=pty.openpty()
tty.setraw(slave)
p=subprocess.Popen([sys.executable,'-u','control.py','--test-pty',os.ttyname(slave)],
                   stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0)
seq=0
data={}
stream=b''
def run(sec,mask=0,op='beat',arg=0,focus=True,stick=None,wait=None):
    global seq,data,stream
    until=now()+sec
    while now()<until:
        assert p.poll() is None, p.returncode
        p.stdin.write((json.dumps(dict(t=now(),op=op,mask=mask,arg=arg,focus=focus))+'\n').encode())
        op='beat'
        if stick is not None:
            seq+=1
            raw=struct.pack('<BBIhhH',1,1,seq,*stick)
            crc=struct.pack('<H',binascii.crc_hqx(raw,65535))
            payload=(raw+crc).replace(b'\x7d',b'\x7d\x5d').replace(b'\x7e',b'\x7d\x5e')
            os.write(master,b'\x7e'+payload+b'\x7e')
        while select.select([p.stdout],[],[],0)[0]:
            buf=os.read(p.stdout.fileno(),8192)
            if not buf: raise RuntimeError('lost controller')
            stream+=buf
            while b'\n' in stream:
                line,stream=stream.split(b'\n',1)
                if line.startswith(b'{'): data=json.loads(line)
        if wait and wait(): return
        time.sleep(.02)
    if wait: raise RuntimeError(f'condition timeout: {data}')

def position(): return data['degrees']
def dif(a,b): return [round(y-x,2) for x,y in zip(a,b)]
def still(a): assert max(map(abs,dif(a,position())))<.5, (a,data)
try:
    run(40,wait=lambda:data.get('ready') and data.get('degrees'))
    run(.55)
    assert max(map(abs,position()))<.3, data
    print('PASS no automatic motion',data)
    for index in range(6):
        for sign in (1,-1):
            start=position()
            run(.85,1<<(index+(0 if sign>0 else 6)),'down',sign*(index+1))
            run(.42,0,'up',sign*(index+1))
            delta=dif(start,position())
            print('Keyboard',sign*(index+1),delta)
            assert delta[index]*sign>3 and all(abs(v)<.6 for i,v in enumerate(delta) if i!=index), data
    print('PASS both directions on J1 through J6, unselected joints stable')
    run(.4,2,'down',2)
    run(.5,2,'blur',focus=False)
    start=position()
    run(.5,2);still(start)
    run(.3)
    run(.4,4,'down',3)
    run(.45,4,'stop')
    start=position()
    run(.4,4);still(start)
    print('PASS focus loss and stop block a held key')
    released=(0,0,0);press=(0,0,1);move=(900,-850,1)
    for n in (1,2,3):
        run(.4,stick=released)
        start=position()
        run(.6,op='mode',arg=n,stick=move)
        still(start)
        run(12,stick=released,wait=lambda:data.get('mode')==n and data.get('note','').startswith('Hold the stick'))
        run(.25,stick=press)
        run(1.75,stick=move)
        run(.55,stick=released)
        delta=dif(start,position())
        print('STM32 pair',n,delta)
        a=2*n-2
        assert delta[a]>4 and delta[a+1]<-4 and all(abs(v)<.6 for j,v in enumerate(delta) if j not in (a,a+1)), data
        if n<3:
            run(.45,stick=released)
    print('PASS all three joystick pairs')
    run(.3,stick=press)
    run(.4,stick=move)
    run(.8)
    start=position()
    run(.6,stick=move);still(start)
    assert data.get('issue'), data
    print('PASS serial timeout latches and stops',data)
    run(.5,op='stop')
    run(.9,1,'down',1)
    run(.4)
    assert position()[0]-start[0]>3
    print('PASS keyboard recovered')
finally:
    p.stdin.close()
    p.wait(timeout=10)
    os.close(slave);os.close(master)
