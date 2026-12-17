"""Offline recovery of a known rigid tag mount from measured body rotations."""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arm' / 'calibration'))
from vision_model import fit_pose_model, validate_vision_models


def test_pose():
    rng = np.random.default_rng(72)
    optics = dict(calibrated=True, width=1280, height=1024, fx=800, fy=800, cx=640, cy=512,
                  distortion=[0.]*5, tag_size_m=.056)
    rot = Rotation.from_rotvec([.2, -.1, .45])
    trans = np.array([12., -23., 39.])
    offset = np.array([7., 13., -60.])
    mount = Rotation.from_rotvec([.15, .2, -.4])
    square = np.array([[-28,-28,0],[28,-28,0],[28,28,0],[-28,28,0]])
    pairs = []
    for i in range(36):
        body = Rotation.from_rotvec(rng.uniform(-.4,.4,3))
        camera = rng.uniform([-90,-80,370],[90,80,540])
        arm = rot.apply(camera)+trans-body.apply(offset)
        corners = camera+(rot.inv()*body*mount).apply(square)
        pixels = corners[:,:2]/corners[:,2:]*800+[640,512]
        pairs.append(dict(vision_xyz_mm=camera.tolist(), arm_xyz_mm=arm.tolist(),
                          body_to_arm_xyzw=(body.as_quat()*(-1)**i).tolist(),
                          resolution=[1280,1024], corners_px=pixels.tolist(),
                          optics=optics, mocap_timestamp_us=i))
    for fixed in (None, offset.tolist()):
        result = fit_pose_model(pairs, fixed)
        np.testing.assert_allclose(result['tag_offset_body_mm'],offset,atol=1e-5)
        np.testing.assert_allclose(result['translation_mm'],trans,atol=1e-5)
        assert (Rotation.from_quat(result['tag_rotation_body_xyzw'])*mount.inv()).magnitude() < 1e-6
    _, scores = validate_vision_models(pairs)
    assert scores['mocap_pose']['max_error_mm'] < 1e-5
    for row in pairs:
        row.pop('optics')
    assert 'mocap_pose' not in validate_vision_models(pairs)[1]


def test_extended():
    from vision_control import VisionControl, settings_for
    from vision_model import error_trends
    v = VisionControl.__new__(VisionControl)
    v.record = dict(reference={}, settings=settings_for(dict(tag_id=0)), pairs=[], visibility={'1':'edge'})
    assert v.record['settings']['pairs'] == 96
    samples = [dict(timestamp_us=i, command_ticks=[100*(i%3), i, 0, 0],
                    position=[12*(i%3), 10*(i//3%8), 10*(i//24)]) for i in range(168)]
    def observe(row, *_):
        x,y,z = row['position']
        return 'visible',dict(reference_timestamp_us=row['timestamp_us'], arm_xyz_mm=row['position'],
                              corners_px=[[100+x,100+y]]*4, resolution=[640,480],vision_xyz_mm=[x,y,400+z])
    v.record['pairs'] = [observe(row)[1] for row in samples[2:38]]
    seen, fits = [], []
    v.move = lambda row, ref: seen.append(row['timestamp_us']) or row['command_ticks']
    v.check = lambda: None
    v.pair = observe
    v.save = lambda record: setattr(v,'record',record)
    def fit(**kwargs):
        fits.append(len(v.usable_pairs()))
        if len(fits)<3:
            raise ValueError('synthetic validation failure')
    v.fit = fit
    v.sample(samples,[0]*4)
    assert fits == [96,104,112] and len(seen)==76 and not set(seen).intersection(range(1,38))
    trends = error_trends(v.usable_pairs(), np.tile([1.,-2.,2.], (112,1)))
    for groups in trends.values():
        assert sum(b['n'] for b in groups) == 112
        assert all(b['bias']==[1.,-2.,2.] and b['rms']==3 for b in groups if b['n'])


if __name__ == '__main__':
    test_extended()
    test_pose()
    print('synthetic OK')
