"""Convert internal metre poses to explicitly versioned millimetre API poses."""

COORDINATE_UNIT = 'mm'
COORDINATE_SCHEMA_VERSION = 2


def pose_to_mm(pose):
    if pose is None:
        return None
    result = dict(pose, unit=COORDINATE_UNIT)
    for axis in ('x', 'y', 'z'):
        result[axis + '_m'] = pose[axis]
        result[axis + '_mm'] = result[axis] = pose[axis] * 1000.
    result['distance_mm'] = pose['distance_m'] * 1000.
    # Rotation is dimensionless. Only the translation column changes scale.
    if 'T_camera_tag' in pose:
        result['T_camera_tag_m'] = [list(row) for row in pose['T_camera_tag']]
        matrix = [list(row) for row in pose['T_camera_tag']]
        for row in range(3):
            matrix[row][3] *= 1000.
        result['T_camera_tag'] = matrix
    return result


def tags_to_mm(tags):
    return [{**tag, 'pose': pose_to_mm(tag['pose'])} for tag in tags]
