"""Run with the calibration environment, without a motor bus or camera."""
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'arm' / 'calibration'))
from vision_control import Observation, TagReader, VisionControl, near_edge, stable_tag
from vision_control import sampling_reference, settings_for
from yaw_control import YawControl
from sts import ServoError
from static_spatial import StaticSpatial, home_ticks, validate_home
from mocap_motion import configured_end, verify_end_home
from vision_model import AircraftTarget, AIRCRAFT_OFFSET_MM


class AlignmentTests(unittest.TestCase):
    def test_shared_home(self):
        data = dict(origin=dict(ticks=[1034,3057,2007], fixed_ticks=[1023,2037,2529]))
        self.assertEqual(home_ticks(data), [1023,1034,3057,2007,2037,2529])
        self.assertIsNone(configured_end(data))
        data['home_ticks'] = [1023,1034,3057,2007,2038,1566]
        self.assertEqual(configured_end(data), [2038,1566])
        self.assertEqual(data['origin']['fixed_ticks'][-1], 2529)
        limits = [dict(left=dict(ticks=0), right=dict(ticks=4095))]*5 + [
            dict(left=dict(ticks=2620), right=dict(ticks=1563))]
        validate_home(home_ticks(data), limits)
        with self.assertRaises(ValueError):
            validate_home([*home_ticks(data)[:5],1562], limits)
        arm = Mock()
        arm.joints = {5:5,6:6}
        arm.active_calibration.side_effect = lambda i: limits[i-1]
        arm.sample.side_effect = [2037,1567,2037,2500]
        verify_end_home(arm, configured_end(data))
        with self.assertRaisesRegex(ValueError, 'ID 6.*1566'):
            verify_end_home(arm, configured_end(data))

    def test_manual_end_uses_active_limits_only_for_fixed_axes(self):
        def limits(a, b):
            return dict(left=dict(ticks=a), right=dict(ticks=b))
        yaw = YawControl.__new__(YawControl)
        yaw.arm = Mock()
        yaw.arm.joints = {i:i for i in range(1,7)}
        yaw.arm.active_calibration.side_effect = {5:limits(2000,2100),6:limits(2620,1563)}.__getitem__
        signature = [limits(900,1100)]*4 + [limits(2040,2050),limits(1604,2600)]
        yaw.check_available = Mock(return_value=signature)
        ticks = [1000]*4 + [2037,1566]
        yaw.arm.sample.side_effect = lambda i: ticks[i-1]
        def check(manual=True):
            ref = dict(origin=dict(fixed_ticks=[1023,*ticks[4:]]))
            return yaw.controlled_pose(dict(manual_end=manual),ref)
        self.assertEqual(check(), ticks)
        with self.assertRaises(ValueError):
            check(False)
        for value in (1563,2620):
            ticks[5] = value
            self.assertEqual(check(), ticks)
        for value in (1562,2621):
            ticks[5] = value
            with self.assertRaisesRegex(ValueError, 'ID 6.*1563–2620'):
                check()
        ticks[5], ticks[0] = 1566, 899
        with self.assertRaisesRegex(ValueError, 'ID 1 '):
            check()

    def test_manual_plane_does_not_write_end(self):
        motion = StaticSpatial.__new__(StaticSpatial)
        motion.arm = Mock(lock=threading.RLock())
        motion.sent_axes = set()
        motion.check = Mock()
        motion.data = dict(origin=dict(fixed_ticks=[1023, 2037, 2529]))
        motion.end_ticks = [1900, 1600]
        self.assertEqual(motion.fixed_targets(), [1023, 1900, 1600])
        signature = [dict(left=dict(ticks=0), right=dict(ticks=4095))]*6
        motion.send_goals([(i, 2000) for i in range(1,7)], signature)
        motion.arm.bus.set_goals.assert_called_once_with([(i, 2000) for i in range(1,5)])
        self.assertEqual(motion.sent_axes, {1,2,3,4})

    def test_yaw_accepts_stable_offsets_and_omits_manual_end(self):
        yaw = YawControl.__new__(YawControl)
        yaw.dataset = dict(yaw_ticks=[813], points=[dict(command_ticks=[2400,1375,2302])],
                           samples=[], end_ticks=[2037,1566])
        yaw.data = dict(origin=dict(fixed_ticks=[1023,2037,1566], position=[0]*3,
                                    quaternion=[0,0,0,1]), coordinate_frame='mocap_world',
                        automatic_settings=dict(thresholds=dict(landing_seconds=.6)))
        yaw.arm = Mock(simulate=False)
        yaw.cancel = Mock()
        yaw.check = Mock()
        yaw.send_goals = Mock()
        yaw.save_dataset = Mock()
        final = [818,2474,1421,2301,2100,1629]
        yaw.read_ticks = Mock(return_value=final)
        frames = [dict(position=[1,2,3], quaternion=[0,0,0,1], timestamp_us=i*100000)
                  for i in range(25)]
        # An outage after the command must discard the partial window.
        yaw.frame = Mock(side_effect=[*frames[:5], OSError('offline'), *frames[5:]])
        with patch('mocap_motion.time.monotonic', side_effect=np.arange(200)*.04):
            yaw.capture([dict(left=dict(ticks=0), right=dict(ticks=4095))]*6)
        yaw.send_goals.assert_called_once()
        self.assertEqual(yaw.send_goals.call_args.args[0], [(1,813),(2,2400),(3,1375),(4,2302)])
        row = yaw.save_dataset.call_args.args[0]['samples'][0]
        self.assertEqual(row['command_ticks'], [813,2400,1375,2302])
        self.assertEqual(row['ticks'], final)
        self.assertEqual(row['landing']['resets'], 1)
        self.assertGreaterEqual(row['landing']['seconds'], .6)
        self.assertGreaterEqual(row['timestamp_us'], 1100000)

    def test_yaw_requires_confirmed_write(self):
        yaw = YawControl.__new__(YawControl)
        yaw.stable_pose = Mock(return_value=([], dict(timestamp_us=1)))
        yaw.send_goals = Mock(side_effect=ServoError('目标寄存器未确认'))
        with self.assertRaises(ServoError):
            yaw.measure_yaw([], [], {}, None)
        yaw.stable_pose.assert_called_once_with(size=1)

    def test_inverse_extension(self):
        aircraft = AircraftTarget.__new__(AircraftTarget)
        aircraft.workspace = Mock()
        rotation = Rotation.from_euler('ZYX', [1., .3, -.9])
        aircraft.workspace.transform.rotation = rotation
        aircraft.center = np.array([13., -50., 230.])
        def camera(p):
            return aircraft.center + rotation.inv().apply(p)
        for angle, sign in [(90,1),(-90,-1)]:
            tag = camera([0,sign*150,sign*32])
            np.testing.assert_allclose(aircraft.target(tag, [50,angle,sign*32]), camera([100,0,0]))
        np.testing.assert_allclose(aircraft.target(camera([200,0,0])), camera([200-AIRCRAFT_OFFSET_MM,0,0]))
        np.testing.assert_allclose(aircraft.target(aircraft.center,[0,0,0]),aircraft.center)
        with self.assertRaises(ValueError):
            aircraft.target(camera([10,0,0]), [20,0,0])
        for angle in (-90, -2, 0, 2, 90):
            for z in (-150, 0, 120, 220, 320):
                tag = camera(Rotation.from_euler('z', angle, degrees=True).apply([350, 0, z]))
                np.testing.assert_allclose(aircraft.target(tag, [130, angle, -60]), camera([220, 0, z+60]))
        for x in (0, 50, 129):
            with self.assertRaises(ValueError):
                aircraft.target(camera([x, 0, 800]), [130, 2, -60])
        np.testing.assert_allclose(aircraft.target(camera([130,0,300]), [130,2,60]), camera([0,0,240]))
        np.testing.assert_allclose(aircraft.target(aircraft.center, [0,22,-60]), camera([0,0,60]))

    def test_manual_end_keeps_original_reference_and_checks_drift(self):
        ref = dict(origin=dict(fixed_ticks=[1023, 2037, 2529]))
        record = dict(reference=ref, settings=settings_for(dict(tag_id=0)))
        self.assertIs(sampling_reference(record), ref)
        record['settings']['manual_end'] = True
        with self.assertRaises(ValueError):
            sampling_reference(record)
        record['end_ticks'] = [1900, 1600]
        adjusted = sampling_reference(record)
        self.assertEqual(ref['origin']['fixed_ticks'], [1023, 2037, 2529])
        self.assertEqual(adjusted['origin']['fixed_ticks'], [1023, 1900, 1600])
        YawControl.check_fixed([0]*4 + [1901, 1602], adjusted)
        with self.assertRaises(ServoError):
            YawControl.check_fixed([0]*4 + [1901, 1700], adjusted)

    def test_manual_end_replaces_only_sample_end_ticks(self):
        controller = VisionControl.__new__(VisionControl)
        controller.record = dict(reference=dict(origin=dict(fixed_ticks=[1023, 2037, 2529])),
                                 settings=settings_for(dict(tag_id=0, manual_end=True, pairs=5)),
                                 pairs=[], end_ticks=[1900, 1600])
        controller.check = Mock()
        controller.move = Mock(return_value=None)
        row = dict(timestamp_us=1, command_ticks=[1023, 2, 3, 4], ticks=[1024, 2, 3, 4, 2037, 2529])
        with self.assertRaisesRegex(ValueError, '已存位姿不足'):
            controller.sample([row], row['ticks'])
        self.assertEqual(controller.move.call_args.args[0]['ticks'], [1024, 2, 3, 4, 1900, 1600])
        self.assertEqual(row['ticks'][-2:], [2037, 2529])

    corners = [[11, 11], [628, 11], [628, 468], [11, 468]]

    def test_each_edge_and_corner(self):
        self.assertFalse(near_edge(self.corners, [640, 480]))
        for index in range(4):
            for point in ([10, 45], [629, 45], [42, 10], [42, 469], [-1, 45]):
                corners = self.corners.copy()
                corners[index] = point
                self.assertTrue(near_edge(corners, [640, 480]))
        for invalid in (None, self.corners[:3], [[1, float('nan')]] * 4):
            with self.assertRaises(ValueError):
                near_edge(invalid, [640, 480])

    def test_decode_rejects_only_edge_tag(self):
        reader = TagReader('http://localhost/api/detections/stream')
        pose = dict(x_mm=1, y_mm=2, z_mm=3)
        packet = dict(coordinate_schema_version=2, coordinate_unit='mm', frame_id=10,
                      published_monotonic_ns=20000, resolution=[640, 480],
                      tags=[dict(id=0, pose=pose, corners_px=self.corners),
                            dict(id=1, pose=pose, corners_px=[[9, 40], *self.corners[1:]])])
        snapshot = reader.decode(packet)
        valid, excluded = (reader.select(i, snapshot) for i in (0, 1))
        self.assertEqual(valid.corners_px, self.corners)
        np.testing.assert_array_equal(valid.point, [1, 2, 3])
        self.assertIsNone(excluded.point)
        self.assertEqual(stable_tag([excluded]), ('edge', None))
        self.assertEqual(excluded.corners_px[0], [9, 40])

    def test_wait_for_recovery_and_continuous_stability(self):
        point = np.array([4., 5., 6.])
        frames = [Observation('cam', i * 10000, None if i < 90 else point) for i in range(180)]
        frames[106] = frames[106]._replace(point=None, edge=True)
        frames[118] = frames[118]._replace(point=point + 8.)
        status, result = stable_tag(frames)
        self.assertEqual(status, 'visible')
        self.assertEqual(result.stamp, 1390000)
        self.assertEqual(stable_tag(frames[:80]), ('missing', None))
        self.assertEqual(stable_tag(frames[-10:]), ('unstable', None))

    def test_live_geometry_before_alignment(self):
        controller = VisionControl.__new__(VisionControl)
        controller.lock = threading.RLock()
        controller.yaw = Mock(lock=threading.RLock())
        controller.record = controller.lease = None
        reader = controller.feedback_reader = Mock()
        reader.read.return_value = Observation('cam', 1, np.ones(3), self.corners, [640, 480])
        live = controller.live_tag()
        self.assertEqual(live['corners_px'], self.corners)
        self.assertIsNone(live['pose'])
        reader.read.return_value = Observation('cam', 2, None, [[2, 5]] * 4, [640, 480], True)
        live = controller.live_tag()
        self.assertTrue(live['edge'])
        self.assertIsNone(live['pose'])

    def test_base_translation_is_fixed_in_world_axes(self):
        controller = VisionControl.__new__(VisionControl)
        home = dict(position=[0., 1700., 0.], quaternion=[0., 0., 0., 1.])
        controller.record = dict(settings=dict(translated_origin=True), mocap_origin=home)
        reference = dict(coordinate_frame='mocap_world', origin=dict(home, position=[0., 0., 0.]))
        frame = dict(position=[10., 1720., 30.], quaternion=Rotation.from_euler('z', 1.).as_quat())
        sample = controller.mocap_sample(frame, reference)
        np.testing.assert_allclose(sample['position'], [10., 20., 30.])
        controller.record['settings']['translated_origin'] = False
        np.testing.assert_allclose(controller.mocap_sample(frame, reference)['position'], sample['position'])
        for cls in (StaticSpatial, YawControl, VisionControl):
            pos, rot = cls.relative_measurement(frame, dict(reference, mocap_origin=home))
            np.testing.assert_allclose(pos, sample['position'])
            changed = dict(frame, position=[10.,1720.,30.])
            pos, rot = cls.relative_measurement(frame, dict(reference, mocap_origin=changed))
            np.testing.assert_allclose(pos, [0.,0.,0.])
            self.assertAlmostEqual(rot.magnitude(), 0.)

    def test_mocap_brackets_and_saved_geometry(self):
        controller = VisionControl.__new__(VisionControl)
        home = dict(position=[0., 0., 0.], quaternion=[0., 0., 0., 1.])
        reference = dict(coordinate_frame='mocap_world', origin=home)
        controller.record = dict(settings=dict(pose_source='mocap'))
        controller.yaw = Mock()
        ticks = [1000] * 6
        controller.stable_pose = Mock(side_effect=[(ticks, dict(home, timestamp_us=i)) for i in (1, 2)])
        controller.fresh_frames = Mock(return_value=[
            Observation('cam', i * 50000, np.ones(3), self.corners, [640, 480]) for i in range(5)])
        sample = dict(command_ticks=ticks[:4], ticks=ticks, timestamp_us=8)
        outcome, pair = controller.pair(sample, ticks, reference)
        self.assertEqual(outcome, 'visible')
        self.assertEqual(pair['corners_px'], self.corners)
        self.assertEqual(pair['resolution'], [640, 480])
        before, after = controller.stable_pose.call_args_list
        self.assertEqual(before.kwargs, dict(size=8, timeout=15.))
        self.assertEqual(after.kwargs, dict(after=1, size=5, timeout=15.))


if __name__ == '__main__':
    unittest.main()
