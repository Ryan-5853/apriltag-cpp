"""Passive multi-point registration. The archived plane and inverse are immutable."""
import threading
import time
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from plane_calibration import read_automatic
from spatial import FIXED_TOLERANCE, poses_are_stable

FIT = 5
CHECK = 2


def rigid(src, dst):
    a, b = src.mean(0), dst.mean(0)
    u, s, vt = np.linalg.svd((src-a).T @ (dst-b))
    # Two independent directions determine a proper rotation, even on a plane.
    if np.linalg.det(vt.T @ u.T) < 0:
        vt[-1] *= -1
    rot = Rotation.from_matrix(vt.T @ u.T)
    return rot, b-rot.apply(a)


def reference(rows, ticks):
    """Estimate archived XYZ and relative rotation from *measured* joint positions."""
    q = np.asarray([r['ticks'] for r in rows], float) - ticks
    dist = np.linalg.norm(q, axis=1)
    idx = dist.argsort()[:64]
    if len(idx) < 20 or dist[idx[0]] > 95 or dist[idx[11]] > 230:
        raise ValueError('附近历史回读不足，请选取采样密集的内部点')
    x = q[idx] / 100.
    w = 1 / (1 + (dist[idx]/100.)**2)
    X = np.column_stack((np.ones(len(x)), x, x*x, x[:,[0,0,1]]*x[:,[1,2,2]]))
    # Ridge-stabilized local quadratic, with an unpenalized intercept.
    H = X.T @ (w[:,None]*X) + np.diag([0]+[.0002]*3+[.008]*6)
    coeff = np.linalg.solve(H, X.T*w)
    if np.linalg.norm(coeff[0]) > 1.25:
        raise ValueError('当前位置超出可靠插值范围，请换到采样区域内部')
    pos = np.array([rows[i]['position'] for i in idx])
    att = Rotation.from_quat([rows[i]['quaternion'] for i in idx])
    B = coeff @ pos
    loss = np.linalg.norm(X @ B - pos, axis=1)
    if np.sqrt(np.average(loss**2, weights=w)) > 4:
        raise ValueError('附近历史样本不一致，请换点')
    relative = Rotation.from_rotvec(coeff[0] @ (att*att[0].inv()).as_rotvec()) * att[0]
    return B[0], relative


def solve(points, level_rel):
    src = np.array([p['position'] for p in points])
    dst = np.array([p['xyz'] for p in points])
    attitude = Rotation.from_quat([p['quaternion'] for p in points])
    old = Rotation.from_quat([p['relative'] for p in points])
    for coords in (src[:FIT], dst[:FIT]):
        sv = np.linalg.svd(coords-coords.mean(0), compute_uv=False)
        if sv[0] < 75 or sv[1] < 38:
            raise ValueError('前五点覆盖不足，请分散到图中不同高度和左右两侧')
    # Fit a changed tracker pivot only along observable directions. At constant
    # tool attitude its entire effect is translation. Do not infer a free scale.
    Q = attitude.as_matrix()
    d = np.zeros(3)
    A = (Q[:FIT]-Q[:FIT].mean(0)).reshape(-1, 3)
    U, sv, V = np.linalg.svd(A, full_matrices=False)
    for _ in range(8):
        rot, shift = rigid(src[:FIT]+Q[:FIT]@d, dst[:FIT])
        residual = rot.inv().apply(dst[:FIT]-shift)-src[:FIT]
        gains = np.where(sv > .09, sv/(sv**2+.045**2), 0.)
        d = V.T @ (gains*(U.T @ (residual-residual.mean(0)).ravel()))
    if np.linalg.norm(d) > 120:
        raise ValueError('估计的刚体偏移过大，请检查刚体名称、安装和采点')
    rot, shift = rigid(src[:FIT]+Q[:FIT]@d, dst[:FIT])
    errors = np.linalg.norm(rot.apply(src+Q@d)+shift-dst, axis=1)
    # Reconstruct the virtual zero attitude independently from the position fit.
    zeros = rot.inv()*old.inv()*rot*attitude
    zero = zeros[:FIT].mean()
    orientation_error = np.degrees((zeros*zero.inv()).magnitude())
    rms = float(np.sqrt(np.mean(errors[:FIT]**2)))
    peak = float(max(errors[:FIT]))
    check = float(max(errors[FIT:], default=0))
    angle = float(max(orientation_error))
    passed = rms <= 5 and peak <= 8 and check <= 8 and angle <= 6
    report = dict(rms_mm=rms, peak_mm=peak, check_mm=check, angle_deg=angle,
                  rotation_deg=float(np.degrees(rot.magnitude())), errors_mm=errors.tolist(),
                  offset_mm=d.tolist(), passed=passed and len(points)==FIT+CHECK)
    stamp = points[-1]['timestamp_us']
    mounted = dict(position=(-rot.inv().apply(shift)).tolist(), quaternion=zero.as_quat().tolist(),
                   alignment_xyzw=rot.as_quat().tolist(), alignment_deg=report['rotation_deg'],
                   tracker_offset_mm=d.tolist(), timestamp_us=stamp, multipoint=report)
    level = dict(quaternion=(level_rel*rot*zero).as_quat().tolist(), timestamp_us=stamp)
    return mounted, level, report


class Registration:
    def __init__(self, plane):
        self.plane = plane
        self.busy = False
        self.reset()

    def reset(self):
        self.points, self.result, self.error = [], None, ''
        self.context = None
        self.revision = uuid4().hex

    def identity(self):
        p = self.plane
        src = p.spatial.mocap_source
        return (p.arm.session, id(p.spatial.data), p.automatic_revision, p.model_revision,
                tuple(sorted(src.settings.items())) if src else p.spatial.mocap_url)

    def status(self):
        data = self.plane.spatial.data
        mounted = data.get('mocap_origin') or {}
        if not self.busy and self.context and self.context != self.identity():
            self.reset()
            self.error = '实例、标定或数据源已变化，请重新采点'
        return dict(busy=self.busy, revision=self.revision, error=self.error,
                    uv=[pt['uv'] for pt in self.points],
                    report=self.result[2] if self.result else None,
                    saved=mounted.get('multipoint'), can_restore='prior_mount' in data)

    def compute(self):
        self.result = None
        self.error = ''
        self.revision = uuid4().hex
        if len(self.points) >= FIT:
            try:
                self.result = solve(self.points, self.level_rel)
                if not self.result[2]['passed']:
                    r = self.result[2]
                    if r['rms_mm'] > 5 or r['peak_mm'] > 8 or r['check_mm'] > 8 or r['angle_deg'] > 6:
                        self.error = '误差超限，请撤销异常点或重采。原标定未改变'
            except (ValueError, np.linalg.LinAlgError) as exc:
                self.error = str(exc)

    def command(self, body):
        p = self.plane
        with p.condition, p.spatial.lock, p.arm.lock:
            self.status()
            if self.busy or body.get('revision') != self.revision:
                raise ValueError('正在采点或页面已更新，请稍后重试')
            op = body.get('op')
            data = p.spatial.data
            if p.token is not None:
                p.check_owner(body)
            elif p.arm.spatial_busy or p.arm.draft or p.spatial.job:
                raise ValueError('请先停止当前任务')
            if op == 'reset':
                self.reset()
            elif op == 'undo' and self.points:
                self.points.pop()
                self.compute()
            elif op == 'capture':
                if not p.token or not p.applied or p.pending or p.write_warning:
                    raise ValueError('请启用拖动并选定目标，停稳后再采点')
                if len(self.points) >= FIT+CHECK:
                    raise ValueError('已采满，请先撤销或重置')
                if data['coordinate_frame'] != 'mocap_world' or p.arm.simulate:
                    raise ValueError('需要真机动捕世界坐标系标定')
                self.busy = True
                self.error = ''
                self.context = self.identity()
                threading.Thread(target=self.capture, args=(p.token,p.applied,data), daemon=True).start()
            elif op in ('apply','restore'):
                if p.token or body.get('session') != p.arm.session or not p.arm.bus:
                    raise ValueError('请连接机械臂并停止拖动控制后再保存')
                new = data.copy()
                keys = ('mocap_origin','mocap_level')
                if op == 'restore':
                    if 'prior_mount' not in data:
                        raise ValueError('暂无可恢复的变换')
                    for key in keys:
                        new.pop(key, None)
                    new.update(new.pop('prior_mount'))
                else:
                    if not self.result or not self.result[2]['passed'] or self.context != self.identity():
                        raise ValueError('请先完成多点采集与独立验证')
                    mounted, level, report = self.result
                    new.update(mocap_origin=dict(mounted, pairs=self.points), mocap_level=level,
                               prior_mount={k:data[k] for k in keys if k in data})
                p.spatial.save(new)
                p.spatial.error = None
                p.spatial.progress = '已应用多点对齐' if op == 'apply' else '已恢复上次对齐'
                self.reset()
            else:
                raise ValueError('无效的多点标定操作')
            return self.status()

    def check(self, token, applied):
        p = self.plane
        if (p.token != token or p.applied is not applied or p.pending or p.write_warning
                or self.context != self.identity()):
            raise ValueError('目标、串口或参考数据已变化，请停稳后重采')

    def capture(self, token, applied, data):
        p = self.plane
        try:
            frames, values, feedback = [], [], []
            start = time.monotonic()
            while time.monotonic()-start < 2.8:
                with p.condition, p.arm.lock:
                    self.check(token, applied)
                    joints = [p.arm.joints[i] for i in range(1,7)]
                    if any(j.get('error') or j.get('ticks') is None or j.get('feedback_timed_out')
                           or time.monotonic()-(j.get('feedback_at') or 0) > 1.3 for j in joints):
                        raise ValueError('关节回读过期或异常，请检查串口后重采')
                    ticks = [j['ticks'] for j in joints]
                    stamps = [j['feedback_at'] for j in joints]
                    if any(abs(j.get('speed') or 0)>5 for j in joints):
                        raise ValueError('机械臂仍在运动，请停稳后采点')
                frame = p.spatial.frame(ticks)
                if not frames or frame['timestamp_us'] != frames[-1]['timestamp_us']:
                    if frames and not 0 < frame['timestamp_us']-frames[-1]['timestamp_us'] < 500000:
                        raise ValueError('动捕时间不连续，请重采')
                    frames.append(frame)
                    values.append(ticks)
                    feedback.append(stamps)
                if (len(frames) >= 8 and time.monotonic()-start >= .55 and
                        min(feedback[-1]) > start and np.all(np.ptp(feedback,axis=0)>0)):
                    break
                time.sleep(.055)
            else:
                raise ValueError('动捕或关节回读更新不足，请停稳后重试')
            if np.max(np.ptp(values,axis=0)) > 4 or not poses_are_stable(frames,position_mm=1.5,angle_deg=1.):
                raise ValueError('采集期间有移动或抖动，请重采')
            ticks = np.median(values,axis=0)
            if np.any(np.abs(ticks[[0,4,5]]-applied['fixed_ticks']) > [5,FIXED_TOLERANCE,FIXED_TOLERANCE]):
                raise ValueError('底座、腕旋转或夹爪偏离原标定，请恢复固定轴')
            if np.max(np.abs(ticks[1:4]-applied['command_ticks'])) > 45:
                raise ValueError('关节回读偏离指令过大，请检查是否受阻')
            auto = read_automatic(p.automatic_path, data)
            rows = (auto or {}).get('samples',[]) or data['samples']
            xyz, rel = reference(rows, ticks[1:4])
            plane = p.inverse.model['plane']
            uv = np.array([plane['u_axis'],plane['v_axis']]) @ (xyz-plane['origin_xyz_mm'])
            if np.linalg.norm(uv-applied['uv_mm']) > 14:
                raise ValueError('历史回读与平面目标不一致，请换到内部点')
            if any(np.linalg.norm(uv-pt['uv']) < 25 for pt in self.points):
                raise ValueError('与已采点过近，请选择至少相隔 25 mm 的位置')
            flat = sorted(rows, key=lambda r:abs(r.get('pitch_deg',0.)))[:40]
            level_rel = Rotation.from_quat([r['quaternion'] for r in flat]).mean()
            point = dict(position=np.mean([f['position'] for f in frames],axis=0).tolist(),
                         quaternion=Rotation.from_quat([f['quaternion'] for f in frames]).mean().as_quat().tolist(),
                         timestamp_us=frames[-1]['timestamp_us'], ticks=ticks.tolist(),
                         xyz=xyz.tolist(), relative=rel.as_quat().tolist(), uv=uv.tolist())
            with p.condition:
                self.check(token, applied)
                self.level_rel = level_rel
                self.points.append(point)
                self.compute()
        except Exception as exc:
            with p.condition:
                self.error = str(exc) or '采点失败，请重试'
        finally:
            with p.condition:
                self.busy = False
