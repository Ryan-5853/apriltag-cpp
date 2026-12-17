"""Reconstruct local interpolation coverage and retain measured probe outcomes."""

import json

import numpy as np
from scipy.ndimage import binary_fill_holes
from scipy.spatial import Delaunay, QhullError
from plane_thresholds import plane_thresholds

GRID_SPACING = 15.
MAX_GRID_POINTS = 2500
COVERAGE_VERSION = 1


def rectangle_grid(bounds, spacing):
    counts = np.ceil((bounds[:, 1] - bounds[:, 0]) / spacing)
    if not np.all(np.isfinite(counts)) or np.prod(counts + 1) > MAX_GRID_POINTS:
        raise ValueError('矩形过大，请缩小需求范围')
    u, v = [np.unique(np.r_[low + np.arange(int(count)) * spacing, high])
            for (low, high), count in zip(bounds, counts)]
    return np.array([(x, y) for y in v for x in u])


def enclosed_holes(grid, covered):
    width = np.count_nonzero(grid[:, 1] == grid[0, 1])
    mask = covered.reshape(-1, width)
    return (binary_fill_holes(mask) & ~mask).ravel()


def point_key(uv):
    return tuple(round(float(value), 8) for value in uv)


def saved_probes(automatic):
    probes = {}
    if automatic is None:
        return probes
    if 'command_probes' in automatic:
        return {point_key(r['target_uv_mm']): r for r in automatic['command_probes'].values()}
    priority = dict(level=0, unresolved=1, stalled=2, unreachable=3, verified=4)
    for key, run in automatic['runs'].items():
        bounds = np.asarray(run.get('bounds_uv_mm') or json.loads(key), dtype=float)
        for field, spacing in (('outcomes', run.get('spacing_mm', GRID_SPACING)),
                               ('sparse_outcomes', run.get('sparse_spacing_mm', GRID_SPACING / 2))):
            outcomes = run.get(field, {})
            if not outcomes:
                continue
            grid = rectangle_grid(bounds, spacing)
            for index, row in outcomes.items():
                index = int(index)
                if not 0 <= index < len(grid):
                    continue
                uv = point_key(grid[index])
                existing = probes.get(uv, {})
                rank = (priority.get(row.get('state'), -1), row.get('observation_version', 0), row.get('recorded_at_ns', 0))
                previous_rank = (priority.get(existing.get('state'), -1), existing.get('observation_version', 0),
                                 existing.get('recorded_at_ns', 0))
                if rank >= previous_rank:
                    probes[uv] = row
    return probes


def triangulate(points):
    if len(points) < 3:
        return np.empty((0, 3, 2))
    try:
        return points[Delaunay(points).simplices]
    except QhullError:
        return np.empty((0, 3, 2))


def triangle_geometry(triangles):
    edges = np.roll(triangles, -1, axis=1) - triangles
    length = np.linalg.norm(edges, axis=2)
    cross = edges[:, 0, 0] * edges[:, 1, 1] - edges[:, 0, 1] * edges[:, 1, 0]
    valid = np.abs(cross) > 1e-8
    halfspaces = np.zeros((*triangles.shape[:2], 3))
    normals = edges[valid, :, ::-1] * [1., -1.] * np.sign(cross[valid, None, None])
    normals /= length[valid, :, None]
    halfspaces[valid, :, :2] = normals
    halfspaces[valid, :, 2] = -np.sum(normals * triangles[valid], axis=2)
    radius = np.divide(length.prod(axis=1), 2 * np.abs(cross),
                       out=np.full(len(cross), np.inf), where=valid)
    return halfspaces, length, cross, radius


def inside_triangles(points, halfspaces):
    values = np.einsum('pd,ted->pte', points, halfspaces[:, :, :2]) + halfspaces[None, :, :, 2]
    return np.any(np.all(values <= 1e-8, axis=2), axis=1)


def outline_edges(parts):
    edges = {}
    for part in parts:
        for start, end in zip(part['vertices_uv_mm'], part['vertices_uv_mm'][1:] + part['vertices_uv_mm'][:1]):
            key = tuple(sorted((point_key(start), point_key(end))))
            if key in edges:
                del edges[key]
            else:
                edges[key] = [start, end]
    return list(edges.values())


def coverage_mesh(static, grid_triangles, measured, blocked, thresholds=None):
    """Keep short local triangles and interpolation supported by adjacent seed cells."""
    config = plane_thresholds() if thresholds is None else thresholds
    one_cell = len(static) == 4 and len(grid_triangles) == 2
    # A complete 2×2 sweep has no second cell to estimate spacing from.
    # Its measured cell can be thin or folded in UV; preserve that local seed only.
    seed = triangulate(static) if one_cell else static[np.asarray(grid_triangles, dtype=int).reshape(-1, 3)]
    seed_planes, seed_edges, _, seed_radius = triangle_geometry(seed)
    if not len(seed_edges):
        raise ValueError('选出的水平侧样本未覆盖二维区域')
    seed_spacing = max(config['grid_mm'], float(np.median(seed_edges)))
    if not one_cell:
        seed_planes = seed_planes[(seed_edges.max(axis=1) <= config['seed_edge_factor'] * seed_spacing) &
                                  (seed_radius <= config['seed_radius_factor'] * seed_spacing)]

    triangles = triangulate(np.unique(np.vstack((static, measured)), axis=0))
    planes, edges, cross, radii = triangle_geometry(triangles)
    supported = (edges.max(axis=1) <= config['mesh_edge_mm']) & (radii <= config['mesh_radius_mm'])
    for index in np.flatnonzero(~supported & np.isfinite(radii)):
        triangle = triangles[index]
        probes = np.vstack((triangle, (triangle + np.roll(triangle, -1, axis=0)) / 2,
                            triangle.mean(axis=0)))
        supported[index] = inside_triangles(probes, seed_planes).all()
    if len(blocked):
        for index in np.flatnonzero(supported):
            values = blocked @ planes[index, :, :2].T + planes[index, :, 2]
            supported[index] = not np.any(np.all(values <= 1e-8, axis=1))
    parts = []
    for i in np.flatnonzero(supported):
        vertices = triangles[i] if cross[i] > 0 else triangles[i, ::-1]
        parts.append(dict(vertices_uv_mm=vertices.tolist(), halfspaces=planes[i].tolist(),
                          area_mm2=float(abs(cross[i]) / 2)))
    return parts
