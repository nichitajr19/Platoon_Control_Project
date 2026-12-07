"""Start signal shared between machines (no ROS dependencies).

go_all.py sends a JSON go message, {"go_id": ..., "stamp": wall time [s]}, on a topic that
FleetMQ carries to the other machines; go_relay.py turns each NEW and RECENT go into one
std_msgs/Empty on /go there. The message is repeated for a while by the sender (FleetMQ keeps
only the latest message of a topic and loses some), so the receiver must accept each go_id
once. FleetMQ can also deliver the last message again to a machine that connects later:
a go older than max_age, or sent before the receiver started, is ignored, so a car never
starts on an old go.
"""
import json
import time
import uuid


def make_go(stamp=None, go_id=None):
    """JSON text of a new go message."""
    return json.dumps({'go_id': go_id or uuid.uuid4().hex,
                       'stamp': time.time() if stamp is None else float(stamp)})


class GoFilter:
    """Accept each go once, only if it is recent and newer than the receiver.

    max_age covers the transport delay plus the clock offset between the machines [s].
    """

    def __init__(self, max_age=3.0, start_time=None):
        self.max_age = float(max_age)
        self.start_time = time.time() if start_time is None else float(start_time)
        self.seen = set()

    def check(self, text, now=None):
        """Return (accept, reason) for the JSON text of a go message."""
        now = time.time() if now is None else float(now)
        try:
            d = json.loads(text)
            go_id, stamp = str(d['go_id']), float(d['stamp'])
        except (TypeError, ValueError, KeyError) as e:
            return False, f'bad go message ({e})'
        if go_id in self.seen:
            return False, 'repeated'
        self.seen.add(go_id)
        age = now - stamp
        if age > self.max_age:
            return False, f'too old ({age:.1f} s > {self.max_age:.1f} s)'
        if stamp < self.start_time - self.max_age:
            return False, 'sent before this receiver started'
        return True, f'age {age:.2f} s'
