import csv
import io
import json
import unittest
from unittest.mock import patch

from app import app, camera, DEFAULT
from performance import PerformanceTest, distribution


class PerformanceTests(unittest.TestCase):
    def setUp(self):
        self.perf = PerformanceTest()
        self.addCleanup(self.perf.finish)

    def test_percentiles_and_empty_samples(self):
        self.assertIsNone(distribution([]))
        stats = distribution([0, 10, 20, 30, 40])
        self.assertEqual(stats['count'], 5)
        self.assertEqual(stats['min'], 0)
        self.assertEqual(stats['max'], 40)
        self.assertEqual(stats['mean'], 20)
        self.assertEqual(stats['p50'], 20)
        self.assertAlmostEqual(stats['p99'], 39.6)
        self.assertAlmostEqual(stats['stddev'], 200**.5)
        self.assertEqual(distribution([7])['p99'], 7)

    def test_exact_samples_streams_and_deadline(self):
        with patch('performance.time.perf_counter', return_value=100):
            self.perf.start(10, DEFAULT)
        with patch('performance.time.perf_counter', return_value=101):
            self.perf.record('capture', {'capture_ms': 40}, 99)  # already in flight
            self.perf.record('capture', {'capture_ms': 40}, 100)
            self.perf.record('detection', {'detector_ms': 2, 'tag_count': 1, 'scan_mode': 'roi'}, 100)
            self.perf.record('detection', {'detector_ms': 8, 'tag_count': 0, 'scan_mode': 'full'}, 100)
            self.perf.record('preview', {'draw_ms': 1, 'encode_ms': 3}, 100)
            a = self.perf.snapshot(True)
            b = self.perf.snapshot(True)
        self.assertEqual(a['samples'], b['samples'])  # polling adds no samples
        self.assertEqual(a['sample_counts'], {'capture': 1, 'detection': 2, 'preview': 1})
        self.assertEqual(a['tagged_frames'], 1)
        self.assertEqual(a['metrics']['detector_ms']['statistics']['mean'], 5)
        self.assertEqual(a['scan_counts'], {'roi': 1, 'full': 1})
        with patch('performance.time.perf_counter', return_value=110):
            self.perf.record('capture', {'capture_ms': 99}, 109)
            report = self.perf.snapshot(True)
        self.assertEqual(report['state'], 'completed')
        self.assertEqual(report['elapsed_s'], 10)
        self.assertEqual(report['sample_counts']['capture'], 1)
        self.assertIsNone(report['metrics']['pose_ms']['statistics'])
        json.dumps(report, allow_nan=False)

    def test_manual_stop_restart_and_old_timer(self):
        self.perf.start(30, DEFAULT)
        old_id = self.perf.snapshot()['id']
        with self.assertRaises(RuntimeError):
            self.perf.start(30, DEFAULT)
        self.perf.finish('camera_stopped')
        self.assertEqual(self.perf.snapshot()['reason'], 'camera_stopped')
        self.perf.start(30, DEFAULT)
        self.perf.finish('completed', old_id)
        self.assertTrue(self.perf.is_running())
        self.assertEqual(self.perf.snapshot()['sample_counts']['detection'], 0)
        for invalid in (True, 0, -1, 121, '30', None, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                self.perf.start(invalid, DEFAULT)

    def test_limits_and_nonfinite_values(self):
        self.perf.start(30, DEFAULT)
        self.perf.record('capture', {'capture_ms': float('inf')})
        self.assertIsNone(self.perf.snapshot()['metrics']['capture_ms']['statistics'])
        with self.perf.lock:
            self.perf.session['samples']['capture'] = [{}]*20000
        self.perf.record('capture', {'capture_ms': 1})
        self.assertEqual(self.perf.snapshot()['reason'], 'sample_limit')

    def test_http_test_workflow_and_exports(self):
        client = app.test_client()
        with patch.object(camera, 'performance', self.perf), patch.dict(camera.state, running=True):
            self.assertEqual(client.get('/api/performance').json['state'], 'idle')
            self.assertEqual(client.get('/api/performance/report.json').status_code, 404)
            self.assertEqual(client.post('/api/performance/start', json={'duration_s': 30},
                                         headers={'Origin': 'https://example.com'}).status_code, 403)
            self.assertEqual(client.post('/api/performance/start', json={}).status_code, 400)
            self.assertEqual(client.post('/api/performance/start', json={'duration_s': 121}).status_code, 400)
            self.assertEqual(client.post('/api/performance/start', json={'duration_s': 30}).status_code, 200)
            self.assertEqual(client.post('/api/performance/start', json={'duration_s': 30}).status_code, 409)
            self.assertEqual(client.post('/api/config', json=DEFAULT).status_code, 409)
            self.perf.record('detection', {'detector_ms': 1.25})
            result = client.post('/api/performance/stop', json={}).json
            self.assertEqual(result['reason'], 'manual')
            report = client.get('/api/performance/report.json')
            self.assertEqual(report.json['samples']['detection'][0]['detector_ms'], 1.25)
            self.assertIn('attachment;', report.headers['Content-Disposition'])
            rows = list(csv.reader(io.StringIO(client.get('/api/performance/report.csv').data.decode('utf-8-sig'))))
            target = next(row for row in rows if row and row[0] == 'detector_ms')
            self.assertEqual(float(target[-2]), 1.25)  # p99
        with patch.object(camera, 'performance', PerformanceTest()), patch.dict(camera.state, running=False):
            self.assertEqual(client.post('/api/performance/start', json={'duration_s': 10}).status_code, 409)


if __name__ == '__main__':
    unittest.main()
