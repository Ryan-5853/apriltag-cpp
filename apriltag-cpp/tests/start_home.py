"""Run start_home against simulated servo registers only."""
import json
import os
from pathlib import Path
import pty
import select
import subprocess
import sys

root = Path(sys.argv[1])
table = json.loads((root / 'arm-runtime.json').read_text())
master, slave = pty.openpty()
link = Path('/dev/ttyUSB96')
regs = [bytearray(80) for _ in range(7)]
pose = table['home_ticks'] + table['fixed_ticks']
level = table['level_model']
pose[3] = level['wrist_zero_ticks']
expected=pose[:5]
mode=sys.argv[2]
pose[:5]=[1657,1103,2045,2955,3071]
for i, servo in enumerate(table['servo'], 1):
    row = regs[i]
    for addr, val in [(3,777),(9,servo['min_ticks']),(11,servo['max_ticks']),
                      (31,servo['offset_register']),(42,pose[i-1]),(56,pose[i-1])]:
        row[addr:addr+2] = val.to_bytes(2,'little')
    row[40] = 1
buf = bytearray()
count = closes = opens = 0
blocked = False
link.symlink_to(os.ttyname(slave))
try:
    with subprocess.Popen(['./start_home',str(link),str(root),mode]) as proc:
        while proc.poll() is None:
            if not select.select([master],[],[],.1)[0]:
                continue
            buf.extend(os.read(master,4096))
            while len(buf)>=4 and len(buf)>=buf[3]+4:
                size = buf[3]+4
                pkt = buf[:size]
                del buf[:size]
                assert sum(pkt[2:])%256 == 255
                i, op, addr = pkt[2],pkt[4],pkt[5]
                if i == 254:
                    assert op == 131 and addr == 41
                    assert [pkt[j] for j in range(7,len(pkt)-1,8)]==[1,2,3,4,5]
                    actual=[int.from_bytes(pkt[j+2:j+4],"little") for j in range(7,len(pkt)-1,8)]
                    assert actual==expected,(actual,expected)
                    if mode=="normal":
                        for axis,v in enumerate(actual,1):
                            regs[axis][56:58]=v.to_bytes(2,"little")
                    count+=1
                    continue
                assert op==2, "unexpected servo write"
                assert count==0 or addr!=56, "post-command position poll"
                data=regs[i][addr:addr+pkt[6]]
                resp = bytes([i,len(data)+2,0])+data
                os.write(master,bytes([255,255])+resp+bytes([255-sum(resp)%256]))
        assert proc.returncode==0 and count==1,(proc.returncode,count)
        print(mode,"OK, one direct home command",expected,"no gripper writes")
finally:
    if os.readlink(link)==os.ttyname(slave):
        link.unlink()
