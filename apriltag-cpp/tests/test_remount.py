"""Rigid remount invariance, optionally replaying the current board archive."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arm' / 'calibration'))
from command_motion import pitch_deg
from mocap_motion import MocapMotion, active_origin, remount
from plane_inverse import automatic_reference
from plane_calibration import read_automatic
from static_motion import active_level


def transform(frame, rotation, shift):
    attitude = rotation * Rotation.from_quat(frame['quaternion'])
    return dict(position=(rotation.apply(frame['position']) + shift).tolist(),
                quaternion=(-attitude.as_quat()).tolist(), timestamp_us=123456)


def check(data, frames):
    home = active_origin(data)
    current = data
    for angles in ([1., -3., 4.], [-5., 3., 1.], [0., 0., 0.]):
        rotation = Rotation.from_euler('xyz', angles, degrees=True)
        shift = [103., -54., 71.]
        current = remount(current, transform(home, rotation, shift))
        current = json.loads(json.dumps(current))
        for frame in frames:
            moved = transform(frame, rotation, shift)
            p, r = MocapMotion.relative_measurement(frame, data)
            q, t = MocapMotion.relative_measurement(moved, current)
            np.testing.assert_allclose(p, q, atol=1e-9)
            assert (t*r.inv()).magnitude() < 1e-9
            assert abs(pitch_deg(frame, active_level(data))-pitch_deg(moved, active_level(current))) < 1e-8
    return current


def test_alignment():
    home = dict(position=[1., 2., 3.], quaternion=Rotation.from_euler('xyz', [.4,.1,.3]).as_quat().tolist())
    sample = dict(position=[10., 80., 2.], quaternion=Rotation.from_euler('xyz', [.5,.3,.1]).as_quat().tolist())
    for basis in ('legacy_rotated_z_180', 'mocap_world'):
        check(dict(origin=home, level=home, coordinate_frame=basis), [sample,home])


def archive(root):
    data = json.loads((root/'spatial.static.json').read_text())
    auto = read_automatic(root/'spatial.automatic.json', data)
    home = active_origin(data)
    frames = [dict(position=np.add(home['position'], r['position']),
                   quaternion=(Rotation.from_quat(r['quaternion'])*Rotation.from_quat(home['quaternion'])).as_quat())
              for r in auto['samples']]
    updated = check(data, frames)
    assert automatic_reference(updated) == automatic_reference(data)
    assert read_automatic(root/'spatial.automatic.json', updated) == auto
    print('archive retained', len(frames), 'samples',len(auto['command_probes']), 'probes')


if __name__ == '__main__':
    test_alignment()
    if len(sys.argv)>1:
        archive(Path(sys.argv[1]))
    print('OK')
