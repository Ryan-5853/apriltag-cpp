"""Isolated, synthetic servo register bank. Only accepts PTY traffic."""
import json, os, pty, select, subprocess
from pathlib import Path
table=json.loads(Path("arm-runtime.json").read_text())
master,slave=pty.openpty()
link=Path("/dev/ttyUSB98")
regs=[bytearray(80) for i in range(7)]
for i,s in enumerate(table['servo'],1):
    for addr,val in [(3,777),(9,s['min_ticks']),(11,s['max_ticks']),(31,s['offset_register']),(56,2000)]:
        regs[i][addr:addr+2]=val.to_bytes(2,'little')
    regs[i][40]=1
buf=bytearray()
repeats=opens=closes=0
link.symlink_to(os.ttyname(slave))
try:
    with subprocess.Popen(['./j6_test',str(link)]) as p:
        while p.poll() is None:
            if not select.select([master],[],[],.1)[0]:continue
            buf.extend(os.read(master,4096))
            while len(buf)>=4 and len(buf)>=buf[3]+4:
                size=buf[3]+4
                pkt=buf[:size]
                del buf[:size]
                assert sum(pkt[2:])%256==255
                i,op,addr=pkt[2],pkt[4],pkt[5]
                if i==254:
                    assert op==131 and addr==41
                    if pkt[7]==6:
                        assert len(pkt)==16 and int.from_bytes(pkt[9:11],'little')==1503
                        assert int.from_bytes(regs[6][42:44],'little')==1503,'close sent after release'
                        repeats+=1
                    else:
                        assert list(pkt[7:-1:8])==[1,2,3,4,5]
                    continue
                data=bytearray()
                if op==2:
                    if i==6 and addr==40 and pkt[6]==18:
                        q=int(Path('test_position').read_text().strip() or '-1')
                        if q<0:continue
                        regs[6][56:58]=q.to_bytes(2,'little')
                    data=regs[i][addr:addr+pkt[6]]
                else:
                    assert op==3 and i==6 and addr==41
                    regs[i][addr:addr+len(pkt)-7]=pkt[6:-1]
                    q=int.from_bytes(regs[i][42:44],'little')
                    if q==1503:closes+=1
                    else:
                        assert q==2620
                        opens+=1
                resp=bytes([i,len(data)+2,0])+data
                os.write(master,bytes([255,255])+resp+bytes([255-sum(resp)%256]))
        assert p.returncode==0 and closes==4 and opens==2 and repeats>=8,(p.returncode,closes,opens,repeats)
        print('verified serial packets',closes,opens,repeats)
finally:
    if os.readlink(link)==os.ttyname(slave):link.unlink()
events=[json.loads(x)['event'] for x in Path('grasp-events.jsonl').read_text().splitlines()]
for ev in ['sample','close_ack','power_denied','power_allowed','permission_revoked','emergency','release','read_invalid','recovery','trigger','reset']:
    assert ev in events,ev
print('verified event records',len(events))
