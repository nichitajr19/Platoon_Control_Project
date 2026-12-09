"""Clock offset of each V2V sender, estimated from the messages alone (no ROS dependencies).

Every V2V state carries "timestamp", the sender's wall clock. The receiver needs the age of
the state (now - timestamp) to move the car forward to now. Across machines the two clocks
differ (Windows + WSL PCs drift by up to ~1 s), and the age is then wrong by the offset.

For each sender (key = vehicle_id) we keep the smallest value of

    d = t_rx - stamp = one-way delay + clock offset

over a sliding window. The smallest delay is the fastest message: queueing adds to it,
nothing subtracts. Only that smallest one-way delay is unknown (it needs a round trip), so:

  * 0 <= min d <= max_latency: the clocks agree to within a plausible delay, the stamps are
    used as they are (offset 0);
  * otherwise: offset = min d - latency, i.e. the fastest message is taken to have taken
    `latency` seconds.

local_stamp() returns the stamp moved to the receiver's clock: now - local_stamp is the
age of the state, >= latency for a corrected sender. The window follows a slow drift; a
step of the receiver clock backwards is followed at once, a step forwards after `window` s.
"""
from collections import deque

__all__ = ['ClockOffset']


class ClockOffset:
    """Sliding-minimum estimate of the clock offset of every sender (see the module)."""

    def __init__(self, window=10.0, max_latency=0.15, latency=0.05):
        self.window = float(window)
        self.max_latency = float(max_latency)
        self.latency = float(latency)
        self._mins = {}          # key -> deque of (t_rx, d), d increasing: sliding minimum

    def observe(self, key, stamp, t_rx):
        """Record one message of `key` sent at `stamp` (sender clock), received at `t_rx`."""
        d = float(t_rx) - float(stamp)
        q = self._mins.setdefault(key, deque())
        while q and q[-1][1] >= d:
            q.pop()
        q.append((float(t_rx), d))
        while q[0][0] < float(t_rx) - self.window:
            q.popleft()

    def offset(self, key):
        """Receiver clock - sender clock [s] (0 if unknown or within max_latency)."""
        q = self._mins.get(key)
        if not q:
            return 0.0
        d_min = q[0][1]
        if 0.0 <= d_min <= self.max_latency:
            return 0.0
        return d_min - self.latency

    def local_stamp(self, key, stamp, t_rx):
        """observe(), then the stamp on the receiver's clock."""
        self.observe(key, stamp, t_rx)
        return float(stamp) + self.offset(key)

    def offsets(self):
        """{key: offset} of every sender seen."""
        return {k: self.offset(k) for k in self._mins}
