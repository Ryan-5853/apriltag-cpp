"""Configuration and UI metadata for automatic MLS plane sampling."""

import hashlib
import json


def setting(label, default, minimum, maximum, step):
    return dict(label=label, default=default, min=minimum, max=maximum, step=step)


THRESHOLD_GROUPS = {
    '停稳与水平': {
        'moving_deg': setting('运动暂停俯仰误差（°）', 10., 1., 45., .5),
        'fine_deg': setting('静止俯仰误差上限（°）', 2., .1, 10., .1),
        'random_count': setting('随机验证点数', 30, 1, 500, 1),
        'landing_seconds': setting('二维落点连续停稳（秒）', .6, .1, 5., .1),
        'settle_ticks': setting('停稳窗口内关节回读最大差（ticks）', 3, 0, 4095, 1),
        'settle_seconds': setting('单次停稳复查超时（秒）', .9, .1, 30., .1),
        'settle_frames': setting('停稳动捕帧数', 3, 2, 30, 1),
        'mocap_jitter_mm': setting('动捕位置抖动（mm）', 2., .1, 100., .1),
        'mocap_jitter_deg': setting('动捕姿态抖动（°）', 1.5, .1, 45., .1),
        'mocap_gap_seconds': setting('稳定窗口允许的动捕断帧（秒）', .5, .1, 5., .1),
        'level_deg': setting('静止俯仰容差上限（°）', 10., .1, 60., .1),
        'level_attempts': setting('精调允许反向次数', 12, 0, 60, 1),
        'level_probe_ticks': setting('俯仰精调最大步长（ticks）', 12, 1, 36, 1),
        'level_improvement_deg': setting('继续找平所需最小改善（°）', .25, .05, 5., .05),
        'fixed_ticks': setting('固定轴允许偏差（ticks）', 12, 0, 4095, 1),
        'command_ticks': setting('目标未达时的关节偏差门限（ticks）', 12, 0, 4095, 1),
    },
    '采样与搜索': {
        'position_mm': setting('边界未扩展容差（mm）', 5., .1, 100., .1),
        'separation_mm': setting('新样本与已有样本的最小距离（mm）', 5., 0., 100., .1),
        'grid_mm': setting('二维标定网格（mm）', 15., .5, 100., .5),
        'sparse_grid_mm': setting('补采目标间距（mm）', 7.5, .5, 100., .5),
        'sparse_gap_mm': setting('稀疏点离最近样本的距离（mm）', 7.5, .1, 100., .1),
        'sparse_radius_mm': setting('空洞最大探测半径（mm）', 30., 0., 300., .5),
        'band_mm': setting('扩环宽度（mm）', 50., 1., 500., .5),
        'probes': setting('单点最多试探次数', 5, 1, 30, 1),
        'probe_delta_ticks': setting('相近试探指令的合并门限（ticks）', 3, 0, 1000, 1),
        'correction_ticks': setting('单次修正最大幅度（ticks）', 120, 0, 1000, 1),
        'stall_visits': setting('连续未向外扩展轮数', 3, 1, 30, 1),
        'refit_batch': setting('每多少次探测检查并更新模型', 6, 1, 100, 1),
    },
    '限位证据与边缘跳过': {
        'limit_detection_ticks': setting('限位方向判定余量（ticks）', 1, 0, 1000, 1),
        'limit_feedback_ticks': setting('回读距关节限位容差（ticks）', 12, 0, 1000, 1),
        'limit_inward_ticks': setting('实测限位时的向内对照步长（ticks）', 18, 1, 1000, 1),
        'limit_probe_delta_ticks': setting('限位对照最小回读变化（ticks）', 3, 1, 1000, 1),
        'limit_probe_progress_mm': setting('限位对照最小位移（mm）', 1., .1, 100., .1),
        'edge_clip_ticks': setting('预测越过限位的余量（ticks）', 12, 0, 1000, 1),
        'edge_miss_mm': setting('边缘证据最小实测偏差（mm）', 10., .1, 300., .1),
        'edge_neighbors_mm': setting('同侧失败点搜索半径（mm）', 30., .5, 300., .5),
        'edge_neighbors': setting('边缘跳过所需相邻失败点', 2, 1, 30, 1),
        'hole_neighbors': setting('内部空洞跳过所需相邻失败点', 3, 1, 30, 1),
        'edge_lateral_mm': setting('实测限位影响区横向宽度（mm）', 7.5, 0., 100., .5),
        'edge_forward_mm': setting('实测限位向外影响距离（mm）', 30., 0., 300., .5),
    },
    '蓝区插值': {
        'mesh_edge_mm': setting('局部三角形最长边（mm）', 33., .5, 300., .5),
        'mesh_radius_mm': setting('局部三角形最大外接圆半径（mm）', 21., .5, 300., .5),
        'seed_edge_factor': setting('初采支持最长边倍率', 1.65, .1, 10., .01),
        'seed_radius_factor': setting('初采支持外接圆半径倍率', 1.15, .1, 10., .01),
    },
}

THRESHOLDS = {key: spec for group in THRESHOLD_GROUPS.values() for key, spec in group.items()}
DOMAIN_KEYS = ('position_mm', 'grid_mm', 'mesh_edge_mm', 'mesh_radius_mm', 'seed_edge_factor', 'seed_radius_factor')


def plane_thresholds(values=None, *, level_deg=10.):
    if values is None:
        values = {}
    if not isinstance(values, dict) or values.keys() - THRESHOLDS.keys():
        raise ValueError('采样门限格式无效或包含未知参数')
    result = {}
    for key, spec in THRESHOLDS.items():
        value = values.get(key, level_deg if key == 'level_deg' else spec['default'])
        if type(spec['default']) is int and type(value) is not int:
            raise ValueError(f'{spec["label"]}须为整数')
        if type(value) not in (int, float) or not spec['min'] <= value <= spec['max']:
            raise ValueError(f'{spec["label"]}须在 {spec["min"]:g} 到 {spec["max"]:g} 之间')
        result[key] = int(value) if type(spec['default']) is int else float(value)
    return result


def capture_thresholds(capture):
    settings = capture.get('settings') or {}
    saved = capture.get('automatic_settings') or {}
    return plane_thresholds(saved.get('thresholds'), level_deg=settings.get('horizontal_tolerance_deg', 10.))


def threshold_id(values):
    return hashlib.sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()[:16]
