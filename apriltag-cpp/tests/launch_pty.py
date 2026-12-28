"""Run launch_test against simulated servo registers only."""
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
link = Path('/dev/ttyUSB97')
regs = [bytearray(80) for _ in range(7)]
pose = table['home_ticks'] + table['fixed_ticks']
level = table['level_model']
pose[3] = level['wrist_zero_ticks']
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
    with subprocess.Popen(['./launch_test',str(link),str(root)]) as proc:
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
                        expected=(300,10) if opens else (600,32)
                        assert (int.from_bytes(pkt[j+6:j+8],'little'),pkt[j+1])==expected
                        regs[axis+1][42:44]=regs[axis+1][56:58]=pkt[j+2:j+4]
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
                    assert (int.from_bytes(regs[i][46:48],'little'),regs[i][41])==((2400,254) if closes else (720,48))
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
        print(proc.returncode,count,closes,opens)
        assert proc.returncode == 0 and count==6 and closes==1 and opens==1
        print(count,'level packets,',closes,'closes')
finally:
    if os.readlink(link)==os.ttyname(slave):
        link.unlink()
