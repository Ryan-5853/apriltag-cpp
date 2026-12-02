"""Latest-result SSE delivery. Slow clients skip results instead of queuing them."""
import json
import threading
import time
from units import COORDINATE_UNIT, COORDINATE_SCHEMA_VERSION


class CoordinateBus:
    def __init__(self):
        self.ready = threading.Condition()
        self.sequence = 0
        self.latest = None
        self.event = None

    def publish(self, result):
        result = {'coordinate_unit': COORDINATE_UNIT, 'coordinate_schema_version': COORDINATE_SCHEMA_VERSION, **result}
        # Serialize once per result, outside the capture mailbox and camera lock.
        payload = json.dumps(result, separators=(',', ':'), ensure_ascii=False, allow_nan=False)
        with self.ready:
            self.sequence += 1
            self.latest = result
            self.event = f'id: {self.sequence}\nevent: coordinates\ndata: {payload}\n\n'.encode()
            self.ready.notify_all()

    def snapshot(self):
        with self.ready:
            return self.latest or {'running': False, 'tags': [], 'message': '等待第一帧坐标',
                                   'coordinate_unit': COORDINATE_UNIT, 'coordinate_schema_version': COORDINATE_SCHEMA_VERSION}

    def events(self):
        last = -1
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.event is not None and self.sequence != last, timeout=2)
                seq, event = self.sequence, self.event
            if event is not None and seq != last:
                last = seq
                yield event
            else:
                yield b': keepalive\n\n'
