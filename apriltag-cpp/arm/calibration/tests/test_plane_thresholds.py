import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from arm import Arm
from plane_calibration import AutomaticPlaneCalibration
from plane_control import PlaneControl
from plane_domain import saved_probes
from plane_thresholds import plane_thresholds
from static_spatial import StaticSpatial


class PlaneThresholdTest(unittest.TestCase):
    def test_settings_persist_and_can_be_updated_without_a_serial_session(self):
        with TemporaryDirectory() as directory:
            path = Path(directory)
            arm = Arm(path / 'joints.json', simulate=True)
            spatial = StaticSpatial(arm, path / 'static.json')
            control = PlaneControl(arm, spatial, path / 'inverse.json')
            try:
                control.settings({'thresholds': {'settle_ticks': 12, 'position_mm': 8}})
                control.settings({'thresholds': {'mesh_edge_mm': 28}})
                config = control.status()['sampling_thresholds']
                saved = StaticSpatial(arm, spatial.path).data['automatic_settings']['thresholds']
                self.assertEqual(saved, config)
                self.assertEqual((config['settle_ticks'], config['position_mm'], config['mesh_edge_mm']),
                                 (12, 8, 28))
                self.assertIsNone(arm.bus)
                with self.assertRaisesRegex(ValueError, '须为整数'):
                    control.settings({'thresholds': {'settle_ticks': 1.5}})
                self.assertEqual(control.status()['sampling_thresholds'], config)
            finally:
                control.close()

    def test_grid_changes_preserve_absolute_coordinates_of_previous_attempts(self):
        bounds = [[0., 30.], [0., 30.]]
        a = dict(runs={
            json.dumps(bounds): dict(outcomes={'4': {'state': 'unreachable'}}),
            json.dumps([bounds, 10., 5.]): dict(bounds_uv_mm=bounds, spacing_mm=10., sparse_spacing_mm=5.,
                                               outcomes={'5': {'state': 'stalled'}},
                                               sparse_outcomes={'8': {'state': 'level'}}),
        })
        probes = saved_probes(a)
        self.assertEqual(probes[(15., 15.)]['state'], 'unreachable')
        self.assertEqual(probes[(10., 10.)]['state'], 'stalled')
        self.assertEqual(probes[(5., 5.)]['state'], 'level')

    def test_enabled_thresholds_drive_motion_checks_and_old_misses_can_be_retested(self):
        job = AutomaticPlaneCalibration(
            SimpleNamespace(stable_pose=Mock(return_value=([2007] * 6, {'timestamp_us': 2}))),
            np.array([[0., 30.], [0., 30.]]), False, None, None, None, None,
            thresholds={'settle_ticks': 8, 'settle_frames': 4, 'position_mm': 7., 'grid_mm': 10.})
        ticks, _ = job.settle([2000] * 6, {'timestamp_us': 1})
        self.assertEqual(ticks, [2007] * 6)
        self.assertEqual(job.spatial.stable_pose.call_args.kwargs['size'], 4)
        self.assertEqual(len(job.grid), 16)
        job.inverse = SimpleNamespace(points=np.array([[0., 0.]]), commands=np.array([[2000] * 3]))
        job.low, job.high = np.array([1000] * 3), np.array([3000] * 3)
        job.observe = Mock(return_value={'ticks': [2000] * 3, 'command_ticks': [2000] * 3, 'error_mm': 6.})
        self.assertEqual(job.seek(np.array([0., 0.]), [2000] * 3)[1], 'verified')
        job.probes = {(10., 10.): {'state': 'stalled', 'observation_version': 1}}
        self.assertTrue(job.eligible([10., 10.]))
        with self.assertRaises(ValueError):
            plane_thresholds({'level_deg': float('nan')})
