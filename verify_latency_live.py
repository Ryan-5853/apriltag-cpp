"""Check real SSE delivery, driver timestamp arithmetic and result freshness."""
import json
from pathlib import Path
import time
import urllib.request as u

from performance import distribution

BASE = 'http://127.0.0.1:5000'


def post(path, data):
    with u.urlopen(u.Request(BASE+path, data=json.dumps(data).encode(),
                            headers={'Content-Type':'application/json'}), timeout=15) as r:
        return json.load(r)


def get(path):
    with u.urlopen(BASE+path, timeout=15) as r:
        return json.load(r)


def main():
    # Save the previous session before starting a new test.
    previous = get('/api/performance')
    assert previous['state'] != 'running', 'Another performance test is active'
    if previous['state'] != 'idle':
        previous = get('/api/performance/report.json')
        Path(f"benchmark-saved-{previous['id']}.json").write_text(json.dumps(previous,indent=2))
    post('/api/performance/start', {'duration_s':15})
    received, ages, driver, gaps = [], [], [], []
    first_stream = None
    with u.urlopen(BASE+'/api/coordinates/stream', timeout=10) as response:
        deadline = time.monotonic()+16
        for line in response:
            if not line.startswith(b'data: '):
                continue
            stamp_ns = time.monotonic_ns()
            result = json.loads(line[6:])
            if not result['running']:
                raise AssertionError(result)
            meta = result['capture']
            assert meta['driver_timestamp_clock'] == 'monotonic'
            assert result['published_monotonic_ns'] >= meta['decoded_monotonic_ns'] >= meta['driver_timestamp_ns']
            assert abs(result['driver_to_coordinates_ms'] -
                       (result['published_monotonic_ns']-meta['driver_timestamp_ns'])/1e6) < .001
            if first_stream is None:
                first_stream = result['stream_id']
            assert first_stream == result['stream_id']
            frame_id = result['frame_id']
            if received:
                assert frame_id > received[-1]
                gaps.append(frame_id-received[-1]-1)
            received.append(frame_id)
            ages.append((stamp_ns-result['published_monotonic_ns'])/1e6)
            driver.append((stamp_ns-meta['driver_timestamp_ns'])/1e6)
            if time.monotonic() >= deadline:
                break
    report = get('/api/performance/report.json')
    assert report['state'] == 'completed'
    assert report['sample_counts']['detection'] > 200
    assert report['metrics']['driver_to_coordinates_ms']['statistics'] is not None
    delivery = dict(events=len(received), missing_frame_ids=sum(gaps),
                    server_ready_to_local_client_ms=distribution(ages),
                    driver_timestamp_to_local_client_ms=distribution(driver))
    Path('benchmark-low-latency-live.json').write_text(json.dumps({'report':report,'delivery':delivery},indent=2))
    print(json.dumps({'sample_counts':report['sample_counts'], 'scan_counts':report['scan_counts'],
                     'roi_reason_counts':report['roi_reason_counts'], 'timestamp_sources':report['timestamp_sources'],
                     'metrics':{k:v['statistics'] for k,v in report['metrics'].items()},
                     'delivery':delivery}, indent=2))


if __name__ == '__main__':
    main()
