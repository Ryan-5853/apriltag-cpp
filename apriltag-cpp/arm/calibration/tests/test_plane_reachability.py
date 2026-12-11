import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from plane_calibration import OBSERVATION_VERSION, AutomaticPlaneCalibration, confirmed_limits, coverage_counts
from plane_domain import enclosed_holes, rectangle_grid, saved_probes
from plane_inverse import PlaneInverse, measured_domain
from plane_thresholds import plane_thresholds, threshold_id
from static_motion import StaticMotion


TRIANGLES = [[0, 1, 2], [1, 3, 2]]


def measured_rows(points):
    return np.column_stack((np.asarray(points).reshape(-1, 2), np.full((len(points), 3), 2000)))


def inverse_for(seed, support, probes=None):
    source = measured_rows(seed)
    domain = measured_domain(source, TRIANGLES, measured_rows(support), {}, probes or {})
    return PlaneInverse(dict(version=2, domain=domain, command_limits_ticks=[[1000, 3000]] * 3,
                             sources=[dict(uv_mm=list(point), commanded_ticks=[2000] * 3)
                                      for point in [*seed, *support]]))


class ReachabilityTest(unittest.TestCase):
    def test_separated_clusters_and_isolated_points_do_not_paint_the_gap(self):
        seed = [(-60, -15), (-45, -15), (-60, 0), (-45, 0)]
        support = [(45, -15), (60, -15), (45, 0), (60, 0), (0, 45)]
        inverse = inverse_for(seed, support)
        self.assertTrue(inverse.contains([-52, -8]))
        self.assertTrue(inverse.contains([52, -8]))
        self.assertFalse(inverse.contains([0, -8]))
        self.assertTrue(inverse.contains([0, 45]))
        self.assertFalse(inverse.contains_hull([0, 45]))

    def test_measured_limit_cuts_a_hole_and_a_new_measured_pose_can_open_it(self):
        seed = [(0, 0), (15, 0), (0, 15), (15, 15)]
        probes = {(7., 7.): {'state': 'unreachable'}}
        self.assertFalse(inverse_for(seed, [], probes).contains([7, 7]))
        self.assertTrue(inverse_for(seed, [(7, 7)], probes).contains([7, 7]))

    def test_probe_memory_uses_uv_across_rectangles_and_sampling_modes(self):
        automatic = dict(runs={
            json.dumps([[0., 30.], [0., 30.]]): dict(outcomes={'4': {'state': 'unreachable'}}),
            json.dumps([[15., 45.], [15., 30.]]): dict(
                outcomes={'0': {'state': 'stalled'}},
                sparse_outcomes={'1': {'state': 'stalled', 'visits': 1}}),
        })
        probes = saved_probes(automatic)
        self.assertEqual(probes[(15., 15.)]['state'], 'unreachable')
        self.assertEqual(probes[(22.5, 15.)]['state'], 'stalled')

    def test_sparse_probes_internal_hole_first_and_skips_prior_miss(self):
        seed = [(-45, -45), (-30, -45), (-45, -30), (-30, -30)]
        grid = rectangle_grid(np.array([[-45., 45.], [-45., 45.]]), 15.)
        inverse = inverse_for(seed, [point for point in grid if np.max(np.abs(point)) >= 30])
        job = AutomaticPlaneCalibration(
            SimpleNamespace(check=lambda: None, stable_pose=Mock(return_value=(None, None))),
            np.array([[-45., 45.], [-45., 45.]]), False,
            None, None, None, None, sparse=True)
        job.inverse = inverse
        job.low, job.high = inverse.lo, inverse.hi
        job.covered = inverse.contains(job.grid)
        job.probes = {(0., 0.): {'state': 'stalled'}}
        job.run_state = {'added': 0, 'summary': {'sparse': 0, 'unresolved_holes': 0}}
        job.save, job.report, job.refit = Mock(), Mock(), Mock()
        job.measured_uv = Mock(return_value=np.array([-7.5, -7.5]))
        job.probe = Mock(return_value=None)
        inverse.fit_commands = Mock(return_value=np.array([2000] * 3))
        job.fill_sparse()
        indices = [call.args[0] for call in job.probe.call_args_list]
        self.assertTrue(enclosed_holes(job.grid, job.covered)[indices[0]])
        self.assertEqual(job.grid[indices[0]].tolist(), [-7.5, -7.5])
        self.assertTrue(all(np.any(job.grid[index]) for index in indices))

    def test_sparse_frontier_reaches_outside_hull_only_with_local_support_and_safe_prediction(self):
        seed = [(0, 0), (15, 0), (0, 15), (15, 15)]
        job = AutomaticPlaneCalibration(None, np.array([[-30., 30.], [-30., 30.]]), False,
                                        None, None, None, None, sparse=True)
        job.inverse = inverse_for(seed, [])
        job.low, job.high = job.inverse.lo, job.inverse.hi
        job.covered = job.inverse.contains(job.grid)
        job.inverse.fit_commands = lambda uv: np.column_stack((
            np.where(uv[:, 0] <= 15, 2000, 3500), np.full((len(uv), 2), 2000)))
        _, _, gaps, frontier = job.sparse_regions()
        self.assertIn([-7.5, -7.5], job.grid[frontier].tolist())
        self.assertNotIn([-7.5, -7.5], job.grid[gaps].tolist())
        self.assertNotIn([-30., -30.], job.grid[frontier].tolist())
        self.assertNotIn([22.5, 0.], job.grid[frontier].tolist())
        self.assertFalse(job.inverse.contains([-7.5, -7.5]))

    def test_miss_is_checkpointed_without_saving_the_edge_landing(self):
        inverse = inverse_for([(0, 0), (15, 0), (0, 15), (15, 15)], [])
        job = AutomaticPlaneCalibration(SimpleNamespace(report_probe=Mock()), np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None)
        job.inverse, job.probes = inverse, {}
        job.low, job.high = inverse.lo, inverse.hi
        job.run_state = {'pass': 1, 'outcomes': {}}
        job.dataset = {'samples': []}
        job.save = Mock()
        job.seek = Mock(return_value=({'measured_uv_mm': [15, 15], 'error_mm': 21.2}, 'unresolved'))
        job.probe(8, np.array([2000] * 3))
        self.assertEqual(job.dataset['samples'], [])
        self.assertEqual(job.probes[(30., 30.)]['state'], 'stalled')
        self.assertFalse(job.eligible([30, 30]))
        self.assertEqual(job.spatial.report_probe.call_args_list[0].args[0].tolist(), [30., 30.])
        self.assertIsNone(job.spatial.report_probe.call_args_list[-1].args[0])

    def test_stable_pose_with_target_accuracy_uses_measured_joint_ticks(self):
        inverse = inverse_for([(0, 0), (15, 0), (0, 15), (15, 15)], [])
        job = AutomaticPlaneCalibration(None, np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None)
        job.inverse, job.low, job.high = inverse, inverse.lo, inverse.hi
        job.observe = Mock(return_value=dict(ticks=[1980, 2020, 2025], command_ticks=[2000] * 3, error_mm=2.))
        sample, state = job.seek(np.array([15., 15.]), [2000] * 3)
        self.assertEqual(state, 'verified')
        self.assertEqual(sample['command_ticks'], [1980, 2020, 2025])
        self.assertEqual(sample['requested_ticks'], [2000] * 3)

    def test_goal_mismatch_from_old_sampler_can_be_retried_once(self):
        job = AutomaticPlaneCalibration(None, np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None)
        job.low, job.high = np.array([1000] * 3), np.array([3000] * 3)
        job.inverse = SimpleNamespace(fit_commands=Mock(return_value=np.array([2000] * 3)))
        job.probes = {(15., 15.): {'state': 'stalled', 'stall_reason': 'goal_not_reached'}}
        self.assertTrue(job.eligible([15, 15]))
        job.probes[(15., 15.)]['observation_version'] = 1
        self.assertTrue(job.eligible([15, 15]))
        job.inverse.fit_commands.return_value = np.array([900, 2000, 2000])
        self.assertFalse(job.eligible([15, 15]))
        job.inverse.fit_commands.return_value = np.array([2000] * 3)
        job.probes[(15., 15.)]['observation_version'] = OBSERVATION_VERSION
        self.assertFalse(job.eligible([15, 15]))

    def test_goal_mismatch_corrects_from_readback_and_checkpoints_all_axes(self):
        inverse = inverse_for([(0, 0), (15, 0), (0, 15), (15, 15)], [])
        job = AutomaticPlaneCalibration(SimpleNamespace(report_probe=Mock()), np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None)
        job.inverse, job.probes = inverse, {}
        job.low, job.high = inverse.lo, inverse.hi
        job.run_state, job.dataset = {'pass': 1, 'added': 0}, {'samples': []}
        job.save = Mock()
        inverse.fit_commands = lambda points: np.column_stack((
            2000 + points[:, 0], 2000 + 2 * points[:, 1], np.full(len(points), 1900)))
        job.observe = Mock(side_effect=[
            dict(ticks=[2010, 2020, 1900], command_ticks=[2070, 2090, 1900],
                 axis_command_ticks=[1700, 2070, 2090, 1900, 1600, 1500],
                 axis_readback_ticks=[1700, 2010, 2020, 1900, 1601, 1500],
                 measured_uv_mm=[10., 15.], error_mm=25.),
            dict(ticks=[2030, 2050, 1900], command_ticks=[2030, 2050, 1900],
                 axis_command_ticks=[1700, 2030, 2050, 1900, 1600, 1500],
                 axis_readback_ticks=[1700, 2030, 2050, 1900, 1600, 1500],
                 measured_uv_mm=[30., 30.], error_mm=0.),
        ])
        job.probe(8, np.array([2070, 2090, 1900]))
        self.assertEqual(job.observe.call_args_list[1].args[1], [2030, 2050, 1900])
        self.assertEqual(job.run_state['added'], 2)
        outcome = job.probes[(30., 30.)]
        self.assertEqual(outcome['state'], 'verified')
        self.assertEqual([attempt['result'] for attempt in outcome['attempts']], ['goal_not_reached', 'verified'])
        self.assertEqual(outcome['attempts'][0]['command_ticks'], [1700, 2070, 2090, 1900, 1600, 1500])
        self.assertEqual(outcome['attempts'][0]['readback_ticks'], [1700, 2010, 2020, 1900, 1601, 1500])

    def test_failed_goal_keeps_distinct_measured_landings_without_verifying_target(self):
        inverse = inverse_for([(0, 0), (15, 0), (0, 15), (15, 15)], [])
        job = AutomaticPlaneCalibration(SimpleNamespace(report_probe=Mock()), np.array([[0., 45.], [0., 45.]]), False,
                                        None, None, None, None)
        job.inverse, job.probes = inverse, {}
        job.low, job.high = inverse.lo, inverse.hi
        job.run_state, job.dataset = {'pass': 1, 'added': 0}, {'samples': []}
        job.save = Mock()
        inverse.fit_commands = Mock(return_value=np.array([2000] * 3))

        def seek(_uv, _command, *, revisit, attempts, landings):
            for actual in ([25., 25.], [24., 25.], [35., 30.], [50., 50.]):
                landings.append(dict(target_uv_mm=[45., 45.], measured_uv_mm=actual,
                                     command_ticks=[2000] * 3, ticks=[2025, 2000, 1990],
                                     error_mm=float(np.linalg.norm(np.subtract([45., 45.], actual)))))
            return landings[2], 'unresolved'

        job.seek = seek
        job.probe(15, np.array([2000] * 3))
        samples = job.dataset['samples']
        self.assertEqual([row['measured_uv_mm'] for row in samples], [[25., 25.], [35., 30.]])
        self.assertTrue(all(not row['verified'] for row in samples))
        self.assertEqual(samples[0]['command_ticks'], [2025, 2000, 1990])
        self.assertEqual(samples[0]['requested_ticks'], [2000] * 3)
        previous = job.probes[(45., 45.)]
        self.assertEqual(previous['state'], 'stalled')
        self.assertFalse(job.eligible([45., 45.]))
        job.dataset['samples'].append(dict(measured_uv_mm=[0., 45.]))
        self.assertFalse(job.eligible([45., 45.]))
        job.dataset['samples'].append(dict(measured_uv_mm=[40., 36.]))
        self.assertTrue(job.eligible([45., 45.]))

    def test_sparse_rechecks_failed_target_after_local_samples_make_it_queryable(self):
        spatial = SimpleNamespace(check=Mock(), stable_pose=Mock(return_value=(None, None)))
        job = AutomaticPlaneCalibration(spatial, np.array([[0., 15.], [0., 15.]]), False,
                                        None, None, None, None, sparse=True, thresholds={'sparse_gap_mm': 100.})
        job.inverse = inverse_for([(0, 0), (15, 0), (0, 15), (15, 15)], [(5., 7.5)])
        job.inverse.fit_commands = Mock(return_value=np.array([2000] * 3))
        job.low, job.high = job.inverse.lo, job.inverse.hi
        job.covered = job.inverse.contains(job.grid)
        job.probes = {(7.5, 7.5): dict(state='stalled', stall_reason='goal_not_reached',
                                      observation_version=OBSERVATION_VERSION, support_samples=0)}
        job.dataset = {'samples': [dict(measured_uv_mm=[5., 7.5])]}
        job.run_state = {'added': 0, 'summary': {'sparse': 0, 'unresolved_holes': 0}}
        job.save, job.report, job.refit, job.probe = Mock(), Mock(), Mock(), Mock(return_value=None)
        job.measured_uv = Mock(return_value=np.array([5., 7.5]))
        job.fill_sparse()
        self.assertTrue(job.inverse.contains([7.5, 7.5]))
        job.probe.assert_called_once()
        self.assertEqual(job.grid[job.probe.call_args.args[0]].tolist(), [7.5, 7.5])

    def test_adjacent_misses_at_same_limit_defer_open_edge_without_more_motion(self):
        job = AutomaticPlaneCalibration(SimpleNamespace(), np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None, sparse=True)
        job.low, job.high = np.array([995, 1092, 1019]), np.array([2992, 3101, 2961])
        job.probes = {}
        job.run_state = {'pass': 1}
        job.save, job.seek = Mock(), Mock()
        job.remember_edge_miss([0., 15.], [(0, -1)])
        job.remember_edge_miss([7.5, 15.], [(0, -1)])
        predicted = np.array([870, 2700, 2500])
        self.assertTrue(job.approach_limited([15., 15.], predicted))
        self.assertFalse(job.approach_limited([15., 15.], predicted, protect_hole=True))
        self.assertFalse(job.approach_limited([15., 15.], np.array([1095, 2700, 2500])))
        job.probe(12, predicted)
        job.seek.assert_not_called()
        self.assertEqual(job.probes[(15., 15.)]['stall_reason'], 'adjacent_limit')
        self.assertEqual(len(job.edge_misses[(0, -1)]), 2)

    def test_settle_change_does_not_reopen_same_limit_miss(self):
        job = AutomaticPlaneCalibration(None, np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None, thresholds={'settle_ticks': 20})
        point = (15., 15.)
        job.low, job.high = np.array([995, 1092, 1019]), np.array([2992, 3101, 2961])
        job.inverse = SimpleNamespace(fit_commands=Mock(return_value=np.array([800, 2400, 2500])))
        row = {'state': 'stalled', 'error_mm': 52., 'clipped_limits': [[0, -1]]}
        job.probes = {point: row}
        self.assertFalse(job.eligible(point))
        job.inverse.fit_commands.return_value = np.array([1200, 2400, 2500])
        self.assertTrue(job.eligible(point))
        job.inverse.fit_commands.return_value = np.array([800, 2400, 2500])
        job.retry_stalled = True
        self.assertTrue(job.eligible(point))
        job.retry_stalled = False
        job.thresholds.position_mm = 55.
        self.assertTrue(job.eligible(point))

    def test_right_side_misses_leave_downward_points_eligible(self):
        job = AutomaticPlaneCalibration(None, np.array([[-45., 45.], [-45., 45.]]), False,
                                        None, None, None, None)
        job.frontier_origin = np.zeros(2)
        job.low, job.high = np.array([1000] * 3), np.array([3000] * 3)
        job.remember_edge_miss([20., 0.], [(0, -1)], [8., 0.])
        job.remember_edge_miss([20., -5.], [(0, -1)], [8., -5.])
        raw = np.array([950, 2000, 2000])
        self.assertTrue(job.approach_limited(np.array([25., 0.]), raw))
        self.assertFalse(job.approach_limited(np.array([13., -15.]), raw))
        job.probes = {(15., -30.): {'state': 'stalled', 'stall_reason': 'adjacent_limit'}}
        self.assertTrue(job.eligible([15., -30.]))

    def test_historical_wrist_failures_support_nearby_measured_double_limit_only(self):
        job = AutomaticPlaneCalibration(None, np.array([[-60., 60.], [-60., 60.]]), False,
                                        None, None, None, None)
        job.frontier_origin = np.zeros(2)
        job.low, job.high = np.array([1000] * 3), np.array([3000] * 3)
        both = [800, 3200, 2000]
        job.inverse = SimpleNamespace(fit_commands=lambda points: np.tile(both, (len(points), 1)))
        job.probes = {(35., -35.): dict(state='stalled', error_mm=None, visits=1,
                                        stall_reason='level_restore_unconfirmed')}
        job.load_edge_misses()
        self.assertFalse(job.approach_limited([35., -40.], both))
        job.probes[(40., -30.)] = dict(state='stalled', error_mm=30., clipped_limits=[[0, -1], [1, 1]])
        job.load_edge_misses()
        self.assertTrue(job.approach_limited([35., -40.], both))
        self.assertFalse(job.approach_limited([35., -40.], both, protect_hole=True))
        self.assertFalse(job.approach_limited([35., -40.], [1100, 3200, 2000]))
        self.assertFalse(job.approach_limited([0., -45.], both))

    def test_unlevel_landing_checkpoint_uses_only_read_back_planar_limits(self):
        job = AutomaticPlaneCalibration(None, np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None)
        job.low, job.high = np.array([1000] * 3), np.array([3000] * 3)
        job.dataset, job.probes, job.run_state = {'samples': []}, {}, {'pass': 1}
        reason = 'level_restore_unconfirmed'
        sample = dict(error_mm=27., measured_uv_mm=[10., 12.], ticks=[1004, 2700, 1000],
                      level_failure=reason, stall_reason=reason)
        job.record_probe(8, sample, 'stalled', clipped=[(0, -1), (1, 1), (2, -1)])
        row = job.probes[(30., 30.)]
        self.assertEqual(row['clipped_limits'], [(0, -1)])
        self.assertEqual(row['landing_uv_mm'], [10., 12.])
        self.assertEqual(row['state'], 'stalled')
        self.assertEqual(job.edge_misses, {(0, -1): {(30., 30.): [10., 12.]}})
        self.assertEqual(job.dataset['samples'], [])

    def test_confirmed_region_follows_evidence_and_keeps_failed_points_separate(self):
        grid = rectangle_grid(np.array([[0., 45.], [-30., 0.]]), 15.)
        probes = {(15., 0.): dict(state='unreachable', error_mm=15.,
                                  boundary=dict(axis=0, sign=-1, edge_uv_mm=[0., 0.], direction=[1., 0.])),
                  (15., -15.): dict(state='stalled', stall_reason='measured_search'),
                  (30., -15.): dict(state='stalled', stall_reason='adjacent_limit')}
        inverse = SimpleNamespace(model={'endpoints': [[1000, 3000]] * 3},
                                  fit_commands=lambda points: np.tile([900, 2000, 2000], (len(points), 1)))
        covered = np.zeros(len(grid), dtype=bool)
        confirmed = confirmed_limits(grid, covered, inverse, probes, plane_thresholds())
        self.assertEqual(grid[confirmed].tolist(), [[15., 0.], [30., 0.], [45., 0.]])
        counts = coverage_counts(grid, covered, probes, confirmed=confirmed)
        self.assertEqual(counts['failed_uv_mm'], [[15., -15.]])
        self.assertEqual(counts['deferred_uv_mm'], [[30., -15.]])

    def test_expansion_finishes_nearby_targets_and_continues_after_a_side_fails(self):
        spatial = SimpleNamespace(check=Mock(), stable_pose=Mock(return_value=(None, None)),
                                  relative_measurement=Mock(return_value=([15., 0., 0.], None)))
        job = AutomaticPlaneCalibration(spatial, np.array([[-30., 30.], [-30., 30.]]),
                                        False, None, None, None, None)
        job.frontier_origin = np.zeros(2)
        selected = [(15., 0.), (30., 0.), (0., -15.), (0., -30.)]
        job.covered = np.array([tuple(uv) not in selected for uv in job.grid])
        job.capture = {}
        plane = dict(origin_xyz_mm=[0, 0, 0], u_axis=[1, 0, 0], v_axis=[0, 1, 0])
        job.inverse = SimpleNamespace(model={'plane': plane},
                                      fit_commands=Mock(return_value=np.array([2000] * 3)))
        job.low, job.high = np.array([1000] * 3), np.array([3000] * 3)
        job.run_state = dict(ring=0, added=0)
        job.probes = {}
        job.report, job.refit, job.save = Mock(), Mock(), Mock()
        visited = []
        def probe(index, raw, *, protect_hole):
            uv = job.grid[index]
            visited.append(job.frontier_side(uv))
            return None if uv[0] > 0 else {'measured_uv_mm': uv}
        job.probe = probe
        with patch('plane_calibration.next_band', side_effect=lambda _grid, indices, *_rest: (list(indices), 50.)):
            job.expand()
        self.assertEqual(visited, ['右侧', '右侧', '下方', '下方'])

    def test_next_probe_uses_latest_pose_after_failed_attempt_not_best_sample(self):
        job = AutomaticPlaneCalibration(None, np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None)
        frame = object()
        job.motion = SimpleNamespace(pose=(None, frame))
        job.measured_uv = Mock(return_value=np.array([18., 22.]))
        selected_position = job.last_probe_uv(np.array([0., 0.]), {'measured_uv_mm': [2., 3.]})
        np.testing.assert_array_equal(selected_position, [18., 22.])
        job.measured_uv.assert_called_once_with(frame)

    def test_default_new_level_settings_keep_previous_failed_point_history(self):
        job = AutomaticPlaneCalibration(None, np.array([[0., 30.], [0., 30.]]), False,
                                        None, None, None, None, thresholds={'settle_ticks': 20})
        old = {k: value for k, value in vars(job.thresholds).items()
               if k not in ('level_probe_ticks', 'level_improvement_deg')}
        point = (15., 15.)
        job.probes = {point: {'state': 'stalled', 'threshold_key': threshold_id(old)}}
        self.assertFalse(job.eligible(point))


class CheckedLevelTest(unittest.TestCase):
    def wrist(self, tilt_for):
        level = dict(quaternion=[0., 0., 0., 1.])
        spatial = SimpleNamespace(data={'level': level}, progress='试探低位', send_goals=Mock())
        signature = [{'left': {'ticks': 1000}, 'right': {'ticks': 3000}}] * 6
        motion = StaticMotion(spatial, signature, {4: [1000, 3000]}, 10.)
        commands = []

        def pose(tick):
            orientation = Rotation.from_euler('y', tilt_for(tick), degrees=True)
            return [2000, 2000, 2000, tick, 2000, 2000], dict(quaternion=orientation.as_quat())

        def measure(goals):
            goal = goals[0][1]
            commands.append(goal)
            motion.pose = pose(goal)
            motion.wrist_goal = goal
            return motion.pose

        motion.pose = pose(2000)
        motion.measure = measure
        return motion, commands

    def test_wrong_way_returns_to_best_before_probing_opposite_direction(self):
        motion, commands = self.wrist(lambda tick: (2036 - tick) * .4)
        result = motion.center_checked([1000, 3000], max_adjustments=20,
                                       settle=lambda *pose: pose, probe_ticks=12, improvement_deg=.25)
        self.assertEqual(commands, [1988, 2000, 2012])
        self.assertEqual(result[0], 2012)

    def test_both_directions_worse_stop_at_best_instead_of_scanning_entire_range(self):
        motion, commands = self.wrist(lambda tick: 12. + abs(2000 - tick) * .4)
        result = motion.center_checked([1000, 3000], max_adjustments=20,
                                       settle=lambda *pose: pose, probe_ticks=12, improvement_deg=.25)
        self.assertEqual(commands, [1988, 2000, 2012, 2000])
        self.assertIsNone(result)
        self.assertEqual(motion.level_failure, 'level_directions_exhausted')
