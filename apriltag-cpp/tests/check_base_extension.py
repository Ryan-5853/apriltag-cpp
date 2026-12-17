"""Offline integration check using a copy of the December calibration, no serial I/O."""
import json
import sys
import time
import tempfile
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arm' / 'calibration'))
from workflows import Workflows, FILES, read_json, extend_base


def fake_connection(runtime, ticks):
    runtime.stop.set()
    runtime.poller.join()
    arm = runtime.arm
    for joint in arm.joints.values():
        joint['servo'] = arm.calibration[joint['name']]['servo']
    arm.session = 'offline'
    arm.bus = SimpleNamespace(port=SimpleNamespace(close=lambda: None),
        feedback=lambda axis: (ticks[axis-1], 0, 0, 0),
        identify=lambda axis: arm.joints[axis]['servo'], torque=lambda axis: 0,
        set_torque=lambda *args: None)
    return arm


def run(source, tmp):
    w = Workflows(tmp)
    files = {k: read_json(source/(k+'.json')) for k in FILES}
    initial = w.add('original', files)['added']
    w.select(dict(id=initial))
    old = w.export()
    arm = fake_connection(w.runtime, [790,1056,3089,2019,2037,1566])
    for action in ['begin','capture']:
        arm.command(action, dict(id=1, session='offline', end='left'))
    for bad in [700,813,900]:
        try:
            extend_base(files, 'left', bad, 1)
        except ValueError:
            continue
        raise AssertionError('invalid endpoint accepted')
    w.extend(dict(side='left',session='offline',tick=790,count=1))
    assert w.active != initial
    pending = w.export()
    assert pending['files']['spatial.yaw-slices']['extension']['start']==25
    arm = fake_connection(w.runtime, [1024,1056,3089,2019,2037,1566])
    yaw = w.runtime.yaw
    data = yaw.dataset
    old_rows = [r for r in data['samples'] if r['yaw_command_ticks']==813]
    pivot = np.array(yaw.model['pivot_xy_mm']+[0.])
    turn = Rotation.from_rotvec([0,0,23*2*np.pi/4096])
    remaining = list(reversed(old_rows))
    def measure(goals, *args):
        if len(remaining)==3 and not interrupted[0]:
            interrupted[0]=True
            raise ValueError('offline pause')
        row=remaining.pop(0)
        assert [v for k,v in goals if k in (2,3,4)]==row['command_ticks'][1:]
        return [790]+row['ticks'][1:], dict(row,timestamp_us=row['timestamp_us']+10000000), {}
    yaw.measure_yaw=measure
    yaw.relative_measurement=lambda r,d: (pivot+turn.apply(r['position']-pivot),
                                           turn*Rotation.from_quat(r['quaternion']))
    interrupted=[False]
    for size in [27,30]:
        yaw.collect(dict(session='offline',append=True))
        while yaw.worker:
            time.sleep(.02)
        assert len(yaw.dataset['samples'])==size, yaw.error
    assert yaw.dataset['complete'],yaw.error
    assert not remaining
    v=w.runtime.vision.status()
    assert v['workspace'] and not v['stale'],v['error']
    out=w.export()
    f=out['files']
    for k in ('spatial.automatic','spatial.inverse','spatial.supplemental'):
        assert f[k]==old['files'][k]
    assert f['spatial.static']['samples']==old['files']['spatial.static']['samples']
    assert f['spatial.yaw-slices']['samples'][:25]==old['files']['spatial.yaw-slices']['samples']
    assert f['spatial.vision']['pairs']==old['files']['spatial.vision']['pairs']
    assert len(f['spatial.yaw-space']['slices'])==6
    assert f['spatial.yaw-space']['settings']['range']==[0,766/2500]
    arm.disconnect()
    w.select(dict(id=initial))
    assert w.export()==old
    w.runtime.close()
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arm'))
    from workflow import compile_workflow
    try:
        compile_workflow(pending)
    except ValueError as exc:
        assert 'Yaw' in str(exc)
    else:
        raise AssertionError('pending workflow imported')
    table=compile_workflow(out)
    assert table['servo'][0]['calibrated_limits']==[790,3290]
    assert len(table['yaw']['angles'])==6
    print('PASS left extension, resume, original intact, vision, compiled limits',flush=True)


if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:
        run(Path(sys.argv[1]),Path(tmp))
