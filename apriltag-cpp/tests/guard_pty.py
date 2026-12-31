"""Run guard_test against simulated servo registers only."""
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
link = Path('/dev/ttyUSB95')
regs = [bytearray(80) for _ in range(7)]
# Generate a neutral simulated start pose from the test fixture's limits.
pose = [(axis['min_ticks'] + axis['max_ticks']) // 2 for axis in table['servo']]
for i, servo in enumerate(table['servo'], 1):
    row = regs[i]
    for addr, val in [(3,777),(9,servo['min_ticks']),(11,servo['max_ticks']),
                      (31,servo['offset_register']),(42,pose[i-1]),(56,pose[i-1])]:
        row[addr:addr+2] = val.to_bytes(2,'little')
    row[40] = 1
buf = bytearray()
closes = 0
link.symlink_to(os.ttyname(slave))
try:
    with subprocess.Popen(['./guard_test',str(link),str(root)]) as proc:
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
                    for axis,v in enumerate(actual,1):
                        regs[axis][42:44]=regs[axis][56:58]=v.to_bytes(2,'little')
                    continue
                data=b''
                if op==2:
                    data=regs[i][addr:addr+pkt[6]]
                else:
                    assert op==3 and i==6 and addr==41
                    regs[i][addr:addr+len(pkt)-7]=pkt[6:-1]
                    assert int.from_bytes(regs[i][42:44],'little')==table['gripper_close_ticks']
                    closes+=1
                resp = bytes([i,len(data)+2,0])+data
                os.write(master,bytes([255,255])+resp+bytes([255-sum(resp)%256]))
        assert proc.returncode==0 and closes==3,(proc.returncode,closes)
        print('verified three simulated closes')
finally:
    if os.readlink(link)==os.ttyname(slave):
        link.unlink()
