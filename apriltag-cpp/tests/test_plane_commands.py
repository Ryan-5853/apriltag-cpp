"""Offline tests. Optional argument points to a read-only calibration archive."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arm' / 'calibration'))
from plane_calibration import AutomaticPlaneCalibration, validation_stats, region_settings
from plane_sampling import lattice, predict, supplements, random_targets, inside
from plane_inverse import fit_inverse, PlaneInverse, sent_ticks
from plane_thresholds import plane_thresholds
from command_motion import CommandMotion


def basic():
    rects = [[[-29, 15], [0, 15]], [[0, 15], [0, 30]]]
    grid = lattice(rects, 15)
    assert len(grid) == 8 and inside(grid, rects).all()
    assert len(lattice(region_settings(dict(regions=rects))['regions'], 15)) == 8
    commands = grid @ np.array([[2, 4, 2], [3, 3, 1]]) + 1000
    inv = SimpleNamespace(points=grid, commands=commands)
    assert np.allclose(predict(inv, [30, 0]), [1060, 1120, 1060])
    assert sent_ticks(dict(command_ticks=[1]*3, requested_ticks=[2]*3)) == [2]*3
    assert validation_stats([dict(state='measured', error_mm=x, target_uv_mm=[], measured_uv_mm=[])
                             for x in (3, 4)])['rms_mm'] == np.sqrt(12.5)
    motion = CommandMotion.__new__(CommandMotion)
    motion.settings = SimpleNamespace(settle_ticks=2, settle_frames=3, settle_seconds=.9)
    poses = iter([TimeoutError(), 500, 530, 531, 531])
    def stable(**kwargs):
        x = next(poses)
        if isinstance(x, Exception):
            raise x
        return [x]*6, dict(timestamp_us=x)
    motion.spatial = SimpleNamespace(stable_pose=stable, check=lambda: None)
    assert motion.settle([900]*6, dict(timestamp_us=0))[0] == [531]*6


def landing_window():
    from command_motion import LandingWindow
    settings = SimpleNamespace(**plane_thresholds())
    window = LandingWindow(settings)
    def push(t, tick=1600, x=0., source=None):
        return window.push(t/1000, [tick]*6, dict(position=[x,0,0], quaternion=[0,0,0,1],
                           timestamp_us=1000*(source if source is not None else t)))
    # Slow drift stays below a pairwise threshold but not a whole-window one.
    for i in range(10):
        assert not push(i*100,1600+i)
    assert window.resets >= 2
    assert not push(1000,1609,8.)
    assert not push(1100,1609)
    assert not push(1800,1609)
    for t in range(1900,2400,100):
        assert not push(t,1609)
    assert push(2410,1609)
    assert window.summary()['tick_spans'] == [0]*6
    window.reset()
    for i in range(10):
        assert not push(3000+100*i,source=3000+10*i)
    window.reset()
    for i in range(10):
        assert not push(4000+10*i,source=4000+100*i)
    assert not push(4200,source=100)
    print('landing gate OK')


def movement():
    from scipy.spatial.transform import Rotation
    signature = [dict(left=dict(ticks=0), right=dict(ticks=4095))]*6
    level = dict(quaternion=[0., 0., 0., 1.])
    goals = [1000]*6
    history = []
    frame_id = 0
    def pose(**kwargs):
        nonlocal frame_id
        frame_id += 1
        angle = (goals[3]-1000)*.1 + (12 if goals[1] >= 1016 else 0)
        return [x+40 if i==3 else x for i,x in enumerate(goals)], dict(
            timestamp_us=frame_id, quaternion=Rotation.from_euler('x', angle, degrees=True).as_quat())
    def measure(commands, *args, **kwargs):
        history.append(dict(commands))
        for axis, tick in commands:
            goals[axis-1] = tick
        return pose()
    spatial = SimpleNamespace(cancel=SimpleNamespace(wait=lambda t: None), progress='',
                              data=dict(level=level), stable_pose=pose, check=lambda: None, measure=measure)
    m = CommandMotion(spatial, signature, {a:[0, 4095] for a in (2,3,4)}, 2,
                      SimpleNamespace(**plane_thresholds()))
    m.measure([(4,1000)])
    m.pair = [1000,1000]
    m.measure([(4,1000)])
    assert m.travel([1032,1000], 1000)
    assert m.precise(m.limits[4])
    assert m.wrist_command != m.pose[0][3]
    assert {2:1016,3:1000} in history and goals[1] == 1032
    assert abs((goals[3]-1000)*.1+12) <= 2
    m.pose = ([1]*6, dict(quaternion=Rotation.from_euler('x',5,degrees=True).as_quat()))
    m.wrist_command = m.wrist_goal = 100
    def stuck(goal):
        m.wrist_command = m.wrist_goal = goal
    m.adjust_wrist = stuck
    assert not m.precise([95,105]) and m.exhausted


def sweep_entry():
    from scipy.spatial.transform import Rotation
    from mocap_follow import FrameDelay
    delay = FrameDelay()
    assert delay.sample(1000000, 10.) == 0
    assert delay.sample(1002500, 11.1) > 1
    assert delay.sample(2100000, 11.1) < .01
    signature = [dict(left=dict(ticks=a), right=dict(ticks=b)) for a,b in
                 [(813,3290),(2992,995),(3101,1092),(2961,1019),(2990,1179),(1563,2620)]]
    level = dict(quaternion=[0.,0.,0.,1.])
    goals = [1024,1056,3089,2019,2037,1566]
    steps = []
    def pose(**kwargs):
        angle = ((goals[1]-1056)+(goals[2]-3089)+(goals[3]-2019))*.088
        return goals.copy(), dict(timestamp_us=len(steps), quaternion=Rotation.from_euler(
            'x',angle,degrees=True).as_quat())
    def measure(commands,*args,**kwargs):
        for axis,tick in commands:
            if axis in (2,3):
                steps.append(abs(tick-goals[axis-1]))
            goals[axis-1] = tick
        return pose()
    spatial = SimpleNamespace(cancel=SimpleNamespace(wait=lambda t: None), progress='',
                              data=dict(level=level,origin=dict(ticks=goals[1:4])),
                              stable_pose=pose, check=lambda:None, measure=measure)
    m = CommandMotion(spatial, signature, {2:[1994,2392],3:[2097,2498],4:[1019,2961]},
                      10., SimpleNamespace(**plane_thresholds()))
    m.learn([(1,1024),(5,2037),(6,1566)])
    assert m.pair == [1056,3089]
    m.move_pair([2392,2498])
    center, _ = m.center([1057,2923])
    assert max(steps) <= 16 and goals[1:3] == [2392,2498]
    assert abs(m.pitch()) <= 2 and center == goals[3]
    print('entry max step',max(steps),'final pitch',m.pitch())


def loaded_wrist():
    from scipy.spatial.transform import Rotation
    from static_motion import tilt_degrees
    signature = [dict(left=dict(ticks=2961), right=dict(ticks=1019))]*6
    level = dict(quaternion=[0., 0., 0., 1.])
    for side, initial, gain in [(0.,30.8,.099), (4.,30.8,.099), (14.,30.8,.099), (7.,-30.8,.099), (4.,30.8,-.099), (14.,0.,.099)]:
        history = []
        def pose(tick):
            delta = tick - 1958
            effective = np.sign(delta)*max(0, abs(delta)-24)
            rotation = Rotation.from_euler('x', initial+effective*gain, degrees=True)
            rotation *= Rotation.from_euler('y', side, degrees=True)
            return [0,2023,2533,tick+11,2042,1566], dict(
                timestamp_us=len(history), quaternion=rotation.as_quat())
        def observe(goals, *args, **kwargs):
            history.append(dict(goals)[4])
            return pose(history[-1])
        spatial = SimpleNamespace(data=dict(level=level), check=lambda:None, progress='',
            measure=observe, stable_pose=lambda **kw:pose(history[-1]))
        motion = CommandMotion(spatial, signature, {4:[1019,2961]}, 10.,
                               SimpleNamespace(**plane_thresholds()))
        motion.measure([(4,1958)])
        ok = motion.precise(motion.limits[4])
        tilt = tilt_degrees(motion.pose[1],level)
        print('side',side,'ok',ok,'tilt',round(tilt,2),'wrist range',min(history),max(history),
              'n',len(history))
        if not initial:
            assert len(history) == 1 and ok
            continue
        assert np.all(np.abs(np.diff(history)) <= 36)
        assert np.all(np.diff(history)*initial < 0)
        if gain < 0:
            assert not ok and not motion.exhausted and len(history) == 2
            continue
        assert ok and abs(motion.pitch()) <= 2 and tilt < side+2
        assert not motion.exhausted


def failure_classes():
    from plane_calibration import key
    points = np.array([[0,0],[0,10],[10,0],[10,10]])
    inv = SimpleNamespace(points=points, commands=np.ones((4,3))*100,
        model=dict(domain=dict(edges_uv_mm=[[[10,0],[10,10]]])), anchors={},
        contains=lambda uv: uv[:,0] <= 10)
    w = AutomaticPlaneCalibration.__new__(AutomaticPlaneCalibration)
    w.spatial = SimpleNamespace(report_probe=lambda uv: None)
    w.inverse, w.probes = inv, {}
    w.high, w.low = 500, 0
    w.dataset, w.run_state = dict(samples=[]), dict(added=0, ring=1)
    w.thresholds = SimpleNamespace(**plane_thresholds())
    w.observe = lambda uv, cmd: dict(state='measured', target_uv_mm=uv.tolist(),
        measured_uv_mm=[9,5], error_mm=21, level_exhausted=False)
    uv = np.array([30,5])
    for i in range(3):
        w.attempt(uv, inv, 'expand')
        assert w.probes[key(uv)]['reason'] == ('boundary' if i == 2 else 'suspect')
    assert len(w.dataset['samples']) == 3
    w.high = 50
    w.attempt(uv, inv, 'expand')
    assert w.probes[key(uv)]['reason'] == 'command'
    w.high = 500
    w.observe = lambda uv, cmd: dict(level_exhausted=True)
    w.attempt(uv, inv, 'expand')
    assert w.probes[key(uv)]['reason'] == 'level'


def replay(root):
    def read(name):
        return json.loads((root / ('spatial.'+name+'.json')).read_text())
    capture, legacy, auto = map(read, ['static', 'supplemental', 'automatic'])
    from plane_inverse import valid_supplement
    if not valid_supplement(legacy, capture):
        legacy = None
    def fit():
        return PlaneInverse(fit_inverse(capture, legacy, auto, method=auto['method']))
    inv = fit()
    print('sources', len(inv.points), 'diagnostics', inv.model['report']['nonlinearity_ticks'][:1])
    for row in auto['samples']:
        row['ticks'] = [-999]*3
        row['axis_readback_ticks'] = [-999]*6
    check = fit()
    assert np.array_equal(inv.commands, check.commands) and inv.model['domain'] == check.model['domain']
    regions = [capture['automatic_settings']['bounds_uv_mm']]
    uv = random_targets(inv, regions, 30, np.random.default_rng(42))
    assert len(uv) == 30 and inv.contains(uv).all()
    targets = supplements(inv, regions, SimpleNamespace(**plane_thresholds()), set())
    print('fill', len(targets))
    assert inside(targets, regions).all()
    with TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        spatial = SimpleNamespace(data=capture, check=lambda: None, lock=threading.RLock(),
                                  report_patch=lambda s: None, report_probe=lambda uv: None)
        def run(**kwargs):
            worker = AutomaticPlaneCalibration(spatial, np.array(regions[0]), False, tmp/'auto', tmp/'model',
                                               lambda c: inv, lambda c: legacy, regions=regions,
                                               thresholds={'random_count': 4, 'grid_mm': 100.}, **kwargs)
            worker.observe = lambda uv, cmd: dict(state='measured', reason=None, level_exhausted=False,
                measured_uv_mm=uv.tolist(), target_uv_mm=uv.tolist(), error_mm=0.,
                position=inv.model['plane']['origin_xyz_mm'], ticks=[9999]*3, command_ticks=cmd,
                quaternion=[0, 0, 0, 1], timestamp_us=1)
            worker.run(capture['origin']['signature'])
            return worker.dataset
        (tmp/'auto').write_text(json.dumps(auto))
        data = run(sparse=True, validate=True)
        assert len(data['samples']) == len(auto['samples']) and data['validation_summary']['valid'] == 4
        data = run()
        assert data['command_probes']
        print('probes', len(data['command_probes']))


if __name__ == '__main__':
    basic()
    landing_window()
    movement()
    sweep_entry()
    loaded_wrist()
    failure_classes()
    if len(sys.argv) > 1:
        replay(Path(sys.argv[1]))
    print('OK')
