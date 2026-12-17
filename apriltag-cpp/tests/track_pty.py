"""Run track_test against simulated servo registers only."""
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
link = Path('/dev/ttyUSB98')
regs = [bytearray(80) for _ in range(7)]
pose = table['home_ticks'] + table['fixed_ticks']
level = table['level_model']
pose[3] = level['wrist_zero_ticks']
for i, servo in enumerate(table['servo'], 1):
    row = regs[i]
    for addr, val in [(3,777),(9,servo['min_ticks']),(11,servo['max_ticks']),
                      (31,servo['offset_register']),(56,pose[i-1])]:
        row[addr:addr+2] = val.to_bytes(2,'little')
    row[40] = 1
buf = bytearray()
count = closes = opens = 0
blocked = False
link.symlink_to(os.ttyname(slave))
try:
    with subprocess.Popen(['./track_test',str(link),str(root)]) as proc:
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
                    for j in range(7,len(pkt)-1,8):
                        axis = pkt[j]-1
                        pose[axis] = int.from_bytes(pkt[j+2:j+4],'little')
                        assert int.from_bytes(pkt[j+6:j+8],'little') > 0
                    assert pose[3] == level['wrist_zero_ticks'] - sum(
                        level['signs'][k]*(pose[k+1]-table['home_ticks'][k+1]) for k in range(2))
                    count += 1
                    continue
                data = bytearray()
                if op == 2:
                    if blocked and i == 6 and addr == 40:
                        # A jam causes ID 6 reads to time out until an open goal arrives.
                        continue
                    data = regs[i][addr:addr+pkt[6]]
                else:
                    assert op == 3 and i == 6
                    regs[i][addr:addr+len(pkt)-7] = pkt[6:-1]
                    assert regs[i][41]==254 and int.from_bytes(regs[i][46:48],'little')==2400
                    goal = int.from_bytes(regs[i][42:44],'little')
                    if goal == table['gripper_close_ticks']:
                        closes += 1
                        blocked = closes==3
                    else:
                        assert goal==table['gripper_open_ticks']
                        opens += 1
                        blocked = opens==3
                resp = bytes([i,len(data)+2,0])+data
                os.write(master,bytes([255,255])+resp+bytes([255-sum(resp)%256]))
        assert proc.returncode == 0 and count>0 and closes==3 and opens==4
        print(count,'level packets,',closes,'closes')
finally:
    if os.readlink(link)==os.ttyname(slave):
        link.unlink()
