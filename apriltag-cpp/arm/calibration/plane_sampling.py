"""Planning and diagnostics in measured UV coordinates (mm)."""

import numpy as np
from scipy.spatial import Delaunay, cKDTree
from plane_domain import MAX_GRID_POINTS, point_key


def inside(points, regions):
    return np.logical_or.reduce([np.all((points >= r[:, 0]) & (points <= r[:, 1]), axis=-1)
                                 for r in np.asarray(regions)])


def lattice(regions, spacing):
    points = set()
    for rect in np.asarray(regions):
        lo = np.ceil(rect[:, 0]/spacing - 1e-9).astype(int)
        hi = np.floor(rect[:, 1]/spacing + 1e-9).astype(int)
        if np.prod(np.maximum(0, hi-lo+1)) > MAX_GRID_POINTS:
            raise ValueError('公共点阵太大，请增大间距')
        points.update((u, v) for u in range(lo[0], hi[0]+1) for v in range(lo[1], hi[1]+1))
        if len(points) > MAX_GRID_POINTS:
            raise ValueError('公共点阵超过 2500 点')
    if not points:
        raise ValueError('区域内没有公共点阵点，请调整范围或间距')
    return np.array(sorted(points)) * spacing


def local_fit(points, commands, uv, indices):
    delta = points[indices] - uv
    design = np.column_stack((np.ones(len(indices)), delta))
    weights = 1 / np.maximum(1., np.linalg.norm(delta, axis=1))
    coef, _, rank, _ = np.linalg.lstsq(design * weights[:, None],
                                        commands[indices] * weights[:, None], rcond=1e-7)
    return coef, rank


def predict(inverse, uv):
    order = np.argsort(np.linalg.norm(inverse.points - uv, axis=1))
    for k in (10, 24, len(order)):
        coef, rank = local_fit(inverse.points, inverse.commands, uv, order[:k])
        if rank == 3:
            return coef[0]
    raise ValueError('邻域实测点共线，不能外推')


def supplements(inverse, regions, settings, blocked):
    # Greedy largest empty circles on the measured triangulation. Subdivide
    # long edges too, so open gaps and narrow strips can contribute candidates.
    points = np.unique(inverse.points, axis=0)
    mesh = Delaunay(points)
    centers = mesh.transform[:, :2]
    triangles = points[mesh.simplices]
    delta = triangles[:, :2] - triangles[:, 2:]
    circum = triangles[:, 2] + np.einsum('nji,nj->ni', centers, (delta**2).sum(axis=2)/2)
    edges = (triangles + np.roll(triangles, 1, axis=1))/2
    pool = np.unique(np.vstack((circum, edges.reshape(-1, 2), triangles.mean(axis=1))), axis=0)
    pool = pool[inside(pool, regions) & (mesh.find_simplex(pool) >= 0)]
    distances = cKDTree(points).query(pool)[0]
    keep = distances >= settings.sparse_gap_mm
    pool, distances = pool[keep], distances[keep]
    covered = inverse.contains(pool)
    chosen = []
    for i in np.lexsort((-distances, covered)):
        uv = pool[i]
        if not covered[i] and distances[i] > settings.sparse_radius_mm:
            continue
        if point_key(uv) in blocked:
            continue
        if chosen and np.min(np.linalg.norm(np.asarray(chosen)-uv, axis=1)) < settings.sparse_grid_mm:
            continue
        chosen.append(uv)
        if len(chosen) >= MAX_GRID_POINTS:
            break
    return np.asarray(chosen).reshape(-1, 2)


def random_targets(inverse, regions, count, rng):
    triangles = np.array([part['vertices_uv_mm'] for part in inverse.model['domain']['parts']])
    if not len(triangles):
        raise ValueError('无可随机验证的实测三角形')
    areas = np.abs(np.linalg.det(triangles[:, 1:] - triangles[:, :1]))
    rects = np.asarray(regions)
    sizes = np.prod(rects[:, :, 1]-rects[:, :, 0], axis=1)
    result = []
    for _ in range(100):
        if sizes.sum() < areas.sum()/2:
            # For small regions draw from rectangles; weight overlaps only once.
            selected = rects[rng.choice(len(sizes), 512, p=sizes/sizes.sum())]
            uv = rng.uniform(selected[:, :, 0], selected[:, :, 1])
            multiplicity = np.sum([inside(uv, [r]) for r in rects], axis=0)
            uv = uv[rng.random(len(uv))*multiplicity <= 1.]
            result.extend(uv[inverse.contains(uv)])
        else:
            selected = triangles[rng.choice(len(areas), 512, p=areas/areas.sum())]
            uv = np.einsum('ij,ijk->ik', rng.dirichlet([1, 1, 1], 512), selected)
            result.extend(uv[inside(uv, regions)])
        if len(result) >= count:
            break
    if not result:
        raise ValueError('所绘区域与可查区域没有足够交集')
    return np.asarray(result[:count])


def diagnostics(points, commands):
    dist, neighbors = cKDTree(points).query(points, k=min(11, len(points)))
    gradients, errors, indices = [], [], []
    for i, row in enumerate(neighbors):
        coef, rank = local_fit(points, commands, points[i], row[row != i])
        if rank == 3:
            indices.append(i)
            gradients.append(coef[1:])
            errors.append(np.linalg.norm(coef[0]-commands[i]))

    def worst(values):
        return [dict(uv_mm=points[indices[j]].tolist(), value=round(float(values[j]), 3),
                     command_ticks=commands[indices[j]].tolist())
                for j in np.argsort(values)[::-1][:10]]

    jumps = []
    if indices:
        subset = points[indices]
        gradients = np.asarray(gradients)
        for i, row in enumerate(cKDTree(subset).query(subset, k=min(9, len(subset)))[1].reshape(len(subset), -1)):
            others = row[row != i]
            jumps.append(np.linalg.norm(gradients[i]-np.median(gradients[others], axis=0)) if len(others) else 0.)
    return dict(nonlinearity_ticks=worst(errors), gradient_jump_ticks_per_mm=worst(jumps),
                nearest_p50_p95_max_mm=np.percentile(dist[:, 1], [50, 95, 100]).tolist(),
                rank_deficient=len(points)-len(indices))
