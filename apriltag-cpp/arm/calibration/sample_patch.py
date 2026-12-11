"""Plan and record additional samples inside the requested MLS rectangle."""

import argparse
import json
from pathlib import Path

import numpy as np

from arm import atomic_json
from plane_domain import GRID_SPACING
from plane_inverse import ActuatorRangeError, PlaneInverse, SUPPLEMENT_VERSION, fit_inverse, project, valid_supplement
from spatial import FIXED_TOLERANCE
from static_motion import StaticMotion, tilt_degrees
from static_spatial import AXES, FIXED_AXES, axis_bounds
from sts import ServoError

BOUNDS = np.array([[-200., 0.], [0., 150.]])
SPACING = GRID_SPACING
CLEARANCE = 5.
HORIZONTAL_ADJUSTMENTS = 12


def in_patch(uv):
    return bool(np.all((BOUNDS[:, 0] <= uv) & (uv <= BOUNDS[:, 1])))


def separated(point, cloud, clearance=CLEARANCE):
    return bool(np.all(np.linalg.norm(cloud - point, axis=1) >= clearance))


def plan_patch(inverse, existing, spacing=SPACING, clearance=CLEARANCE):
    axes = [np.unique(np.r_[np.arange(low, high, spacing), high]) for low, high in BOUNDS]
    grid = np.array([(u, v) for v in axes[1] for u in axes[0]])
    outside = grid[~inverse.contains(grid)]
    targets = []
    skipped_range = 0
    for uv in outside:
        if separated(uv, existing, clearance):
            try:
                targets.append(inverse.extrapolate(uv))
            except ActuatorRangeError:
                skipped_range += 1
    return dict(grid_count=len(grid), outside_model_count=len(outside), skipped_range=skipped_range,
                targets=targets)


def prepare(capture, inverse, output, spacing=SPACING, clearance=CLEARANCE):
    model = inverse.model
    key, basis = model['capture_last_timestamp_us'], model['plane']
    if capture['samples'][-1]['timestamp_us'] != key:
        raise ValueError('采样文件和 MLS 模型属于不同批次')
    dataset = dict(version=SUPPLEMENT_VERSION, capture_last_timestamp_us=key, coordinate_frame=capture['coordinate_frame'],
                   bounds_uv_mm=BOUNDS.tolist(), plane=basis, samples=[])
    if output.exists():
        saved = json.loads(output.read_text(encoding='utf-8'))
        if not valid_supplement(saved, capture) or saved['plane'] != basis:
            raise ValueError('已有补采文件不属于当前批次的边界外补采，请另存该补采文件')
        dataset = saved
    positions = [row['position'] for row in capture['samples'] + dataset['samples']]
    existing = project(positions, basis)
    existing = existing[np.all((BOUNDS[:, 0] <= existing) & (existing <= BOUNDS[:, 1]), axis=1)]
    return dataset, existing, plan_patch(inverse, existing, spacing, clearance)


class SamplePatch:
    def __init__(self, spatial, inverse, path, model_path):
        self.spatial, self.inverse, self.path, self.model_path = spatial, inverse, path, model_path

    def refit(self, dataset, counts):
        if len(dataset['samples']) > self.inverse.model.get('supplement_count', 0):
            self.spatial.check()
            self.spatial.progress = '边界外补采 · 正在用有效实测点重新拟合'
            model = fit_inverse(self.spatial.data, dataset)
            self.spatial.check()
            atomic_json(self.model_path, model)
            counts['refitted'] = True
            self.spatial.report_patch(counts)

    def run(self, signature):
        spatial = self.spatial
        capture = spatial.data
        dataset, existing, plan = prepare(capture, self.inverse, self.path)
        targets = plan['targets']
        counts = dict(added=0, added_outside=0, skipped_range=plan['skipped_range'], skipped_level=0,
                      skipped_covered=0, skipped_duplicate=0,
                      remaining=len(targets), saved=len(dataset['samples']), refitted=False)
        spatial.report_patch(counts)
        if not targets:
            self.refit(dataset, counts)
            spatial.progress = '边界外补采完成 · 没有需要执行的目标'
            return

        spatial.progress = '矩形补采 · 等待动捕与关节回读'
        ticks, _ = spatial.stable_pose()
        fixed = capture['origin']['fixed_ticks']
        for axis, goal in zip(FIXED_AXES, fixed):
            if abs(ticks[axis - 1] - goal) > FIXED_TOLERANCE:
                raise ServoError(f'请将固定轴 ID {axis} 调到原采样位置 {goal} ticks')
        limits = {axis: axis_bounds(signature[axis - 1]) for axis in AXES}
        motion = StaticMotion(spatial, signature, limits,
                              capture['settings']['horizontal_tolerance_deg'])
        motion.measure(list(zip(FIXED_AXES, fixed)), fixed=True)
        plane = self.inverse.model['plane']
        position, _ = spatial.relative_measurement(motion.pose[1], capture)
        current = project(position, plane)
        wrist_bounds = motion.limits[4]
        while targets:
            spatial.check()
            nearest = min(range(len(targets)), key=lambda i: np.linalg.norm(targets[i]['uv_mm'] - current))
            target = targets.pop(nearest)
            uv = target['uv_mm']
            spatial.progress = f'边界外补采 · 目标 U {uv[0]:g}、V {uv[1]:g} mm'
            if not separated(uv, existing):
                counts['skipped_duplicate'] += 1
            else:
                motion.measure(list(zip(AXES, target['command_ticks'])))
                if tilt_degrees(motion.pose[1], motion.level) > motion.tolerance:
                    center = motion.center(wrist_bounds, max_adjustments=HORIZONTAL_ADJUSTMENTS)
                else:
                    center = motion.wrist_goal, motion.pose
                ticks, observed = motion.pose if center is None else center[1]
                position, orientation = spatial.relative_measurement(observed, capture)
                current = project(position, plane)
                within_patch = in_patch(current)
                if center is None:
                    counts['skipped_level'] += 1
                elif within_patch and self.inverse.contains(current):
                    counts['skipped_covered'] += 1
                elif within_patch and not separated(current, existing):
                    counts['skipped_duplicate'] += 1
                else:
                    sample = dict(observed, ticks=[ticks[axis - 1] for axis in AXES],
                                  position=position.tolist(), quaternion=orientation.as_quat().tolist(),
                                  command_ticks=[*target['command_ticks'][:2], center[0]],
                                  target_uv_mm=uv, measured_uv_mm=current.tolist(), within_patch=within_patch)
                    spatial.check()
                    dataset['samples'].append(sample)
                    atomic_json(self.path, dataset)
                    if within_patch:
                        existing = np.vstack((existing, current))
                    else:
                        counts['added_outside'] += 1
                    counts['added'] += 1
                    counts['saved'] += 1
            counts['remaining'] = len(targets)
            spatial.report_patch(counts)
        self.refit(dataset, counts)
        refitted = ' · MLS 已更新' if counts['refitted'] else ''
        spatial.progress = f'边界外补采完成 · 新增 {counts["added"]} 个实测点{refitted}'


def main():
    parser = argparse.ArgumentParser(description='预览 U∈[-200,0]、V∈[0,150] 内的补采指令')
    parser.add_argument('--model', type=Path, default=Path('spatial.inverse.json'))
    parser.add_argument('--capture', type=Path, default=Path('spatial.static.json'))
    parser.add_argument('--output', type=Path, default=Path('spatial.supplemental.json'))
    parser.add_argument('--plan', type=Path, default=Path('spatial.supplement-plan.json'))
    args = parser.parse_args()
    try:
        inverse = PlaneInverse(json.loads(args.model.read_text(encoding='utf-8')))
        capture = json.loads(args.capture.read_text(encoding='utf-8'))
        _, _, plan = prepare(capture, inverse, args.output)
        plan.update(bounds_uv_mm=BOUNDS.tolist(), spacing_mm=SPACING, clearance_mm=CLEARANCE)
        atomic_json(args.plan, plan)
        print(json.dumps(dict(grid=plan['grid_count'], outside_model=plan['outside_model_count'],
                              new_targets=len(plan['targets']), skipped_range=plan['skipped_range']),
                         ensure_ascii=False))
    except (OSError, ValueError, KeyError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
